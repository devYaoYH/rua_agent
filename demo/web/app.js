const $ = (id) => document.getElementById(id);
const film = $("film");
const requestedPlan = new URLSearchParams(window.location.search).get("plan");
let state,
  selected,
  currentId,
  trace = [],
  chatSignature = "",
  activitySignature = "",
  expanded = false;
let seenOutcome = {},
  stopAt = null,
  activeStage = "";
const contexts = [
  $("scene-canvas").getContext("2d"),
  $("wrist-canvas").getContext("2d"),
];
const labels = {
  robotics_capture: "Observe mock workspace",
  robotics_build_environment: "Build MuJoCo environment",
  robotics_plan_pickup: "Plan staged scoop pickup",
  robotics_simulate: "Simulate trajectory",
  robotics_inspect: "Verify trajectory bundle",
  robotics_mock_execute: "Run monitored simulation",
  robotics_artifact: "Read workspace artifact",
  robotics_capabilities: "Discover robotics tools",
  robotics_trace_note: "Agent progress",
  robotics_trace_report: "Save trace report",
  robotics_skill: "Read robotics skill",
};
function escapeHTML(value) {
  return String(value ?? "").replace(
    /[&<>"']/g,
    (char) =>
      ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[
        char
      ],
  );
}
function rich(value) {
  return escapeHTML(value)
    .replace(/^#{1,6}\s+(.+)$/gm, "<strong>$1</strong>")
    .replace(/\*\*(.+?)\*\*/g, "<strong>$1</strong>")
    .replace(/\x60([^\x60]+)\x60/g, "<code>$1</code>");
}
function renderChat() {
  const signature = JSON.stringify(state.messages);
  if (signature === chatSignature) return;
  const box = $("chat"),
    nearBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 100;
  box.innerHTML = state.messages
    .map(
      (m) =>
        '<article class="message ' +
        m.role +
        '"><div class="byline">' +
        (m.role === "user" ? "YOU" : "ANTIGRAVITY") +
        "</div><p>" +
        rich(m.text) +
        "</p></article>",
    )
    .join("");
  chatSignature = signature;
  if (nearBottom || state.messages.at(-1)?.role === "user")
    box.scrollTop = box.scrollHeight;
}
function renderActivity() {
  const entries = state.events.filter(
    (e) =>
      e.kind === "tool_started" ||
      e.kind === "tool_completed" ||
      e.kind === "error",
  );
  const visible = expanded
    ? entries.filter((e) => e.kind !== "tool_started")
    : entries.slice(-4).filter((e) => e.kind !== "tool_started");
  const signature = JSON.stringify(visible) + expanded;
  if (signature === activitySignature) return;
  $("activity").innerHTML =
    visible
      .map((e) => {
        const note =
          e.name === "robotics_trace_note"
            ? e.arguments.summary
            : labels[e.name] || e.name || "Agent error";
        return (
          '<div class="activity-item"><span class="event-icon ' +
          (e.ok === false ? "error" : "") +
          '">' +
          (e.ok === false ? "!" : "✓") +
          "</span><span>" +
          escapeHTML(note) +
          '</span><span class="event-time">' +
          (e.duration_s !== undefined ? e.duration_s.toFixed(1) + " s" : "") +
          "</span></div>" +
          (expanded
            ? '<details><summary class="text-button">Details</summary><pre class="event-details">' +
              escapeHTML(JSON.stringify(e, null, 2)) +
              "</pre></details>"
            : "")
        );
      })
      .join("") ||
    '<div class="muted" style="font-size:11px">Workspace tools appear here as the agent works.</div>';
  activitySignature = signature;
}
async function choose(id) {
  selected = state.submissions.find((s) => s.id === id);
  if (!selected) return;
  const changed = currentId !== id;
  currentId = id;
  $("plan-empty").hidden = true;
  $("sequence-link").href = "/media/" + id + "/sequence.json";
  $("review-link").href = selected.review;
  $("sequence-link").classList.remove("disabled");
  $("review-link").classList.remove("disabled");
  $("verification").textContent = selected.inspected
    ? "Bundle verified"
    : "Inspection pending";
  renderWaypoints();
  renderPlans();
  if (changed) {
    stopAt = null;
    activeStage = "";
    trace = [];
    $("drift-banner").hidden = true;
    film.src = selected.video;
    film.load();
    try {
      const response = await fetch("/media/" + id + "/trace.json");
      const paths = await response.json();
      let offset = 0;
      trace = paths.flatMap((path, move) => {
        const rows = path.map((row) => ({
          ...row,
          time: row.t + offset,
          move: move + 1,
        }));
        offset += path.at(-1).t;
        return rows;
      });
    } catch (e) {
      console.warn(e);
    }
  }
}
function renderPlans() {
  $("plans").innerHTML = state.submissions
    .map(
      (s) =>
        '<button class="plan-choice ' +
        (s.id === currentId ? "selected " : "") +
        (s.outcome === "drift_stop" ? "stopped" : "") +
        '" data-plan="' +
        s.id +
        '" title="' +
        escapeHTML(s.goal) +
        '">' +
        (s.outcome === "drift_stop" ? "Stopped · " : "") +
        escapeHTML(s.goal) +
        "</button>",
    )
    .join("");
  document
    .querySelectorAll("[data-plan]")
    .forEach((b) => (b.onclick = () => choose(b.dataset.plan)));
}
function groupedStages() {
  if (!selected) return [];
  return selected.waypoints.reduce((all, wp) => {
    const last = all.at(-1);
    if (last && last.label === wp.stage) {
      last.end = wp.time_s;
      last.moves.push(wp.move);
      last.xyz = wp.tool_m;
    } else
      all.push({
        label: wp.stage || "Reach",
        end: wp.time_s,
        start: last?.end || 0,
        moves: [wp.move],
        xyz: wp.tool_m,
      });
    return all;
  }, []);
}
function renderWaypoints() {
  const stages = groupedStages();
  $("stage-count").textContent =
    stages.length + " stages · " + selected.duration_s.toFixed(1) + " s";
  $("waypoints").innerHTML = stages
    .map(
      (s, i) =>
        '<div class="waypoint" data-stage="' +
        i +
        '"><span class="waypoint-dot"></span><div><div class="waypoint-title">' +
        escapeHTML(s.label) +
        '</div><div class="waypoint-subtitle">' +
        s.xyz.map((v) => (v * 1000).toFixed(0)).join(" / ") +
        ' mm</div></div><span class="waypoint-time">' +
        s.end.toFixed(1) +
        ' s</span><button data-seek="' +
        s.start +
        '" aria-label="Preview ' +
        escapeHTML(s.label) +
        '">▶</button></div>',
    )
    .join("");
  $("stage-marks").innerHTML = stages
    .map(
      (s) =>
        '<span class="stage-mark" style="left:' +
        (s.end / selected.duration_s) * 100 +
        '%"></span>',
    )
    .join("");
  document.querySelectorAll("[data-seek]").forEach(
    (b) =>
      (b.onclick = () => {
        film.currentTime = Number(b.dataset.seek);
        paint();
      }),
  );
}
function telemetry() {
  if (!trace.length) return;
  const t = film.currentTime;
  let low = 0,
    high = trace.length - 1;
  while (low < high) {
    const mid = Math.floor((low + high) / 2);
    if (trace[mid].time < t) low = mid + 1;
    else high = mid;
  }
  const point = trace[low];
  $("tool-position").innerHTML =
    point.xyz
      .map(
        (v, i) =>
          "<span>" +
          ["X", "Y", "Z"][i] +
          " <b>" +
          (v * 1000).toFixed(1) +
          "</b></span>",
      )
      .join("") + "<small>mm</small>";
  const stages = groupedStages(),
    index = stages.findIndex((s) => t <= s.end + 0.001);
  if (activeStage !== String(index)) {
    document
      .querySelectorAll("[data-stage]")
      .forEach((e) =>
        e.classList.toggle("active", Number(e.dataset.stage) === index),
      );
    activeStage = String(index);
  }
  $("current-stage").textContent =
    stages[index]?.label || "Trajectory complete";
}
function paint() {
  if (manualLive) return;
  if (film.readyState < 2) return;
  contexts[0].drawImage(film, 0, 0, 480, 320, 0, 0, 480, 320);
  contexts[1].drawImage(film, 480, 0, 480, 320, 0, 0, 480, 320);
  $("scene-canvas").style.display = "block";
  $("wrist-canvas").style.display = "block";
  const duration = selected?.duration_s || film.duration || 0;
  $("time").textContent =
    film.currentTime.toFixed(1) + " / " + duration.toFixed(1) + " s";
  $("scrub").value = duration ? (film.currentTime / duration) * 1000 : 0;
  $("play").textContent = film.paused ? "▶" : "Ⅱ";
  telemetry();
  if (stopAt !== null && film.currentTime >= stopAt) {
    film.pause();
    stopAt = null;
    showDrift();
  }
}
function animate() {
  paint();
  requestAnimationFrame(animate);
}
function showDrift() {
  $("drift-banner").hidden = false;
  $("drift-banner").textContent =
    "Drift detected · 30 mm tool offset exceeded the 12 mm path bound. Simulated replay stopped. The agent can replan from the last valid feedback.";
}
film.addEventListener("loadeddata", () => {
  $("play").disabled = false;
  $("scrub").disabled = false;
  paint();
});
film.addEventListener("ended", () => {
  if (selected?.outcome === "completed")
    $("plan-status").textContent = "✓ Simulated execution completed";
});
$("play").onclick = () => {
  if (manualLive) setManualLive(false);
  if (film.paused) {
    if (film.currentTime >= film.duration - 0.05) film.currentTime = 0;
    film.play().catch(() => {});
  } else film.pause();
};
$("scrub").oninput = () => {
  film.currentTime =
    (Number($("scrub").value) / 1000) * (selected?.duration_s || film.duration);
  paint();
};
$("speed").onchange = () => (film.playbackRate = Number($("speed").value));
$("toggle-activity").onclick = () => {
  expanded = !expanded;
  $("toggle-activity").textContent = expanded ? "Hide details" : "Show details";
  renderActivity();
};
document.querySelectorAll("[data-prompt]").forEach(
  (b) =>
    (b.onclick = () => {
      $("message").value = b.dataset.prompt;
      $("message").focus();
    }),
);
$("message").addEventListener("keydown", (e) => {
  if (e.key === "Enter" && !e.shiftKey) {
    e.preventDefault();
    $("chat-form").requestSubmit();
  }
});
$("chat-form").onsubmit = async (e) => {
  e.preventDefault();
  const message = $("message").value.trim();
  if (!message) return;
  $("send").disabled = true;
  $("chat-error").textContent = "";
  try {
    const response = await fetch("/api/chat", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ message }),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    $("message").value = "";
    await refresh();
  } catch (e) {
    $("chat-error").textContent = e.message;
    $("send").disabled = false;
  }
};
async function refresh() {
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    if (!response.ok) throw new Error("Connection lost");
    const next = await response.json();
    if (state?.revision === next.revision) return;
    const previousCapture = state?.capture_id;
    const previousSelection = state?.selected_submission;
    state = next;
    $("mcp-status").textContent = state.mcp_connected ? "RUA MCP connected · simulation" : "RUA MCP disconnected";
    $("connection").textContent = state.api_configured
      ? "Antigravity connected"
      : "API key required";
    $("session-label").textContent = state.session;
    $("send").disabled = state.busy || !state.api_configured;
    $("thinking").hidden = !state.busy;
    const tool = state.events.filter((e) => e.kind === "tool_started").at(-1);
    $("thinking-label").textContent =
      state.status === "working"
        ? labels[tool?.name] || "Running robotics tools"
        : "Planning the next step";
    $("agent-dot").style.background = state.busy ? "#c9b36d" : "#78965f";
    if (state.capture_id && previousCapture !== state.capture_id) {
      $("scene-still").src = "/media/" + state.capture_id + "/overview.jpg";
      $("wrist-still").src = "/media/" + state.capture_id + "/photo.jpg";
      if (!selected) {
        const capture = await fetch(
          "/media/" + state.capture_id + "/capture.json",
        ).then((r) => r.json());
        $("tool-position").innerHTML =
          capture.tool_m
            .map(
              (v, i) =>
                "<span>" +
                ["X", "Y", "Z"][i] +
                " <b>" +
                (v * 1000).toFixed(1) +
                "</b></span>",
            )
            .join("") + "<small>mm</small>";
      }
    }
    if (
      !currentId &&
      requestedPlan &&
      state.submissions.some((s) => s.id === requestedPlan)
    )
      await choose(requestedPlan);
    else if (
      state.selected_submission &&
      (!currentId || state.selected_submission !== previousSelection)
    )
      await choose(state.selected_submission);
    else if (currentId) {
      selected = state.submissions.find((s) => s.id === currentId);
      renderPlans();
    }
    if (selected) {
      $("verification").textContent = selected.inspected
        ? "Bundle verified"
        : "Inspection pending";
      $("plan-status").textContent =
        selected.outcome === "drift_stop"
          ? "Simulated replay stopped"
          : selected.outcome === "completed"
            ? "✓ Simulated execution completed"
            : selected.inspected
              ? "✓ Trajectory ready for review"
              : "Trajectory inspection pending";
      if (selected.outcome && seenOutcome[selected.id] !== selected.outcome) {
        seenOutcome[selected.id] = selected.outcome;
        if (selected.outcome === "drift_stop") {
          const stop = selected.feedback.stop;
          stopAt =
            (selected.waypoints[stop.move - 2]?.time_s || 0) +
            stop.reference_time_s;
          film.currentTime = 0;
          film.play().catch(showDrift);
        } else {
          film.currentTime = 0;
          film.play().catch(() => {});
        }
      }
    } else if (!state.busy) {
      $("plan-status").textContent = "✓ Mock workspace ready";
      $("current-stage").textContent = "Awaiting a goal";
    }
    renderChat();
    renderActivity();
  } catch (e) {
    $("connection").textContent = e.message;
  }
}
let manualLive = false, controlBusy = false, controlState = null, selectedJoint = 0;
const channels = [
  ["shoulder_pan", "Base", "Turn"],
  ["shoulder_lift", "Shoulder", "Pivot"],
  ["elbow_flex", "Elbow", "Bend"],
  ["wrist_flex", "Wrist", "Tilt"],
  ["wrist_roll", "Wrist", "Roll"],
  ["gripper", "Gripper", "Open / close"],
];
$("joint-controls").innerHTML = channels.map(([name, label, hint], i) => `
  <div class="joint-row" data-channel="${i}">
    <button type="button" class="joint-select" data-select="${i}" aria-pressed="${i === 0}"><b>${label}</b><span>${hint}</span></button>
    <span id="joint-value-${i}" class="mono joint-value">—</span>
    <button type="button" class="direction-button" data-jog="${i}" data-direction="negative" aria-label="${name === 'gripper' ? 'Close gripper' : label + ' ' + hint.toLowerCase() + ' counterclockwise'}">${name === 'gripper' ? '⇥ ⇤' : '↶'}</button>
    <button type="button" class="direction-button" data-jog="${i}" data-direction="positive" aria-label="${name === 'gripper' ? 'Open gripper' : label + ' ' + hint.toLowerCase() + ' clockwise'}">${name === 'gripper' ? '⇤ ⇥' : '↷'}</button>
  </div>`).join("");
function selectJoint(index) {
  selectedJoint = (index + channels.length) % channels.length;
  document.querySelectorAll("[data-channel]").forEach((row, i) => {
    row.classList.toggle("selected", i === selectedJoint);
    row.querySelector(".joint-select").setAttribute("aria-pressed", String(i === selectedJoint));
  });
}
function setManualLive(enabled) {
  manualLive = enabled;
  $("manual-mode").textContent = enabled ? "Review trajectory" : "Live controls";
  $("manual-panel").classList.toggle("live", enabled);
  const frameLabels = document.querySelectorAll(".frame-label");
  frameLabels[0].textContent = enabled ? "LIVE RUA SIM" : "MUJOCO";
  frameLabels[1].textContent = enabled ? "LIVE WRIST · NOMINAL OPTICS" : "NOMINAL OPTICS";
  if (enabled) {
    film.pause();
    $("scene-canvas").style.display = "none";
    $("wrist-canvas").style.display = "none";
    $("manual-panel").focus({ preventScroll: true });
    $("control-feedback").textContent = "Live simulation. Select a joint and use the arrows. Focus this panel for keyboard control.";
    refreshControl();
    refreshCameras();
  } else {
    if (state?.capture_id) {
      $("scene-still").src = `/media/${state.capture_id}/overview.jpg`;
      $("wrist-still").src = `/media/${state.capture_id}/photo.jpg`;
    }
    paint();
  }
  updateControlButtons();
}
function updateControlButtons() {
  const ready = manualLive && !controlBusy && !state?.busy && controlState?.mode === "holding";
  document.querySelectorAll("[data-jog]").forEach(button => button.disabled = !ready);
  $("arm-enable").disabled = !manualLive || controlBusy || state?.busy || !controlState;
  $("arm-enable").textContent = controlState?.mode === "disabled" ? "Enable arm" : "Disable arm";
}
async function control(tool, args = {}) {
  if (tool !== "robotics_control_stop" && controlBusy) return;
  if (tool !== "robotics_control_stop") controlBusy = true;
  updateControlButtons();
  try {
    const response = await fetch("/api/control", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ tool, arguments: { ...args, target: "simulation" } }),
    });
    const payload = await response.json();
    if (!response.ok || !payload.ok) throw new Error(payload.error?.message || payload.error || "Control failed");
    const result = payload.result;
    if (result.completed === false || result.limited) throw new Error(result.detail || "Movement stopped short");
    $("control-feedback").textContent = result.stopped ? "Stop confirmed by RUA." : "Movement confirmed by RUA. Cameras show measured pose.";
    await refreshControl();
    await refresh();
  } catch (error) {
    $("control-feedback").textContent = error.message;
  } finally {
    if (tool !== "robotics_control_stop") controlBusy = false;
    updateControlButtons();
  }
}
function jog(index, direction) {
  if (!manualLive || controlBusy || state?.busy || controlState?.mode !== "holding") return;
  selectJoint(index);
  const channel = channels[index][0];
  if (channel === "gripper") {
    const step = { 1: .04, 3: .10, 6: .20 }[$("jog-size").value];
    return control("robotics_set_gripper", { opening: Math.max(0, Math.min(1, controlState.gripper_opening + (direction === "positive" ? step : -step))), expected_revision: controlState.revision });
  }
  return control("robotics_jog_joint", { joint: channel, direction, degrees: Number($("jog-size").value), expected_revision: controlState.revision });
}
let controlPollBusy = false;
async function refreshControl() {
  if (controlPollBusy) return;
  controlPollBusy = true;
  try {
    const payload = await fetch("/api/control/state", { cache: "no-store" }).then(r => r.json());
    if (!payload.ok) throw new Error(payload.error.message);
    controlState = payload.result;
    $("arm-mode").textContent = `Arm ${controlState.mode}`;
    channels.forEach(([name], i) => $("joint-value-" + i).textContent = name === "gripper" ? `${Math.round(controlState.gripper_opening * 100)}%` : `${controlState.joints_degrees[name].toFixed(1)}°`);
    if (manualLive) $("tool-position").innerHTML = controlState.tool_m.map((v, i) => `<span>${["X", "Y", "Z"][i]} <b>${(v * 1000).toFixed(1)}</b></span>`).join("") + "<small>mm</small>";
  } catch (error) {
    controlState = null;
    $("arm-mode").textContent = "Station unavailable";
    if (manualLive) $("control-feedback").textContent = error.message;
  } finally { controlPollBusy = false; updateControlButtons(); }
}
function refreshCameras() {
  if (!manualLive) return;
  [["scene-still", "overview"], ["wrist-still", "wrist"]].forEach(([id, camera]) => {
    const image = $(id);
    if (image.dataset.loading === "true") return;
    image.dataset.loading = "true";
    image.onload = image.onerror = () => { image.dataset.loading = "false"; };
    image.src = `/api/control/camera/${camera}?t=${Date.now()}`;
  });
}
document.querySelectorAll("[data-select]").forEach(button => button.onclick = () => selectJoint(Number(button.dataset.select)));
document.querySelectorAll("[data-jog]").forEach(button => button.onclick = () => jog(Number(button.dataset.jog), button.dataset.direction));
$("manual-mode").onclick = () => setManualLive(!manualLive);
$("arm-enable").onclick = () => control("robotics_arm_power", { enabled: controlState?.mode === "disabled" });
$("arm-stop").onclick = () => control("robotics_control_stop");
$("manual-panel").addEventListener("keydown", event => {
  if (!manualLive || event.target.matches("input, textarea, select") || !["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Escape"].includes(event.key)) return;
  event.preventDefault();
  if (event.repeat) return;
  if (event.key === "Escape") return control("robotics_control_stop");
  if (event.key === "ArrowUp") selectJoint(selectedJoint - 1);
  else if (event.key === "ArrowDown") selectJoint(selectedJoint + 1);
  else jog(selectedJoint, event.key === "ArrowRight" ? "positive" : "negative");
});
selectJoint(0);
refresh();
refreshControl();
setInterval(refresh, 1300);
setInterval(() => { if (manualLive) refreshControl(); }, 650);
setInterval(refreshCameras, 500);
animate();
