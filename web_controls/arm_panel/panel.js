const $ = (id) => document.getElementById(id);
const token = document.querySelector('meta[name="panel-token"]').content;
function newClientId() {
  // randomUUID is unavailable on plain HTTP; getRandomValues also works on LAN.
  const bytes = crypto.getRandomValues(new Uint8Array(16));
  bytes[6] = (bytes[6] & 15) | 64; bytes[8] = (bytes[8] & 63) | 128;
  const hex = Array.from(bytes, value => value.toString(16).padStart(2, '0')).join('');
  return `${hex.slice(0,8)}-${hex.slice(8,12)}-${hex.slice(12,16)}-${hex.slice(16,20)}-${hex.slice(20)}`;
}
const session = newClientId();
const headers = { 'Content-Type': 'application/json', 'X-Panel-Token': token, 'X-Session': session };
const names = ['Base rotation', 'Shoulder', 'Elbow', 'Wrist pitch', 'Wrist roll'];
let data = null, arm = null, pending = false, lastFeedback = 0, cameraURL = null, cameraGood = 0;
let releasePending = false;
let geminiBusy = false, geminiProposal = null, geminiEpoch = 0;
names.forEach((name, index) => {
  const row = document.createElement('div');
  row.className = 'joint';
  row.innerHTML = `<div><strong>${name}</strong><small>${['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll'][index]}</small></div><button class="motion" data-joint="${index}" data-sign="-1" aria-label="Decrease ${name}" disabled>−</button><output id="joint-${index}">—</output><button class="motion" data-joint="${index}" data-sign="1" aria-label="Increase ${name}" disabled>+</button>`;
  $('joints').append(row);
});
function showError(error) { $('error').textContent = error; $('error').hidden = !error; }
function fresh() { return arm && Date.now() - lastFeedback < 1200 && Math.abs(Date.now() - Number(BigInt(arm.sampled_unix_nano || '0') / 1000000n)) < 1000; }
function renderButtons() {
  const healthy = fresh() && !arm.fault && !arm.active_trip && !arm.interlocks.length;
  const free = !pending && !data?.busy && !geminiBusy;
  document.querySelectorAll('.motion').forEach(button => button.disabled = !(healthy && free && data?.owner && arm.mode === 'holding'));
  $('enable').disabled = !(healthy && free && !data?.owner && !data?.controlled && ['disabled', 'holding'].includes(arm.mode));
  $('enable').textContent = data?.owner ? 'Control enabled · holding pose' : 'Enable & hold current pose';
  $('release').disabled = !data?.owner || pending;
  $('disable').disabled = !data?.owner || !fresh() || !free;
  $('feedback').textContent = arm?.mode === 'disconnected' ? 'Arm disconnected · motion blocked' : fresh() ? 'Feedback live' : 'Feedback unavailable · motion blocked';
  const geminiConfigured = data?.gemini?.configured;
  $('gemini-analyze').disabled = geminiBusy || !geminiConfigured || !fresh();
  $('gemini-key').textContent = geminiConfigured ? 'API key connected' : 'API key missing';
  $('gemini-key').className = 'badge' + (geminiConfigured ? ' live' : ' warn');
  const actionable = ['move', 'probe_up', 'view_up', 'view_side', 'retreat_up', 'gripper', 'stop'].includes(geminiProposal?.decision?.action?.kind);
  $('gemini-execute').disabled = !(free && fresh() && data?.owner && actionable && !geminiProposal.blockers.length && Date.now() < geminiProposal.expiresAt);
  document.querySelectorAll('[data-verdict]').forEach(b => b.disabled = !data?.gemini?.learning?.latest);
}
async function api(payload, keepalive = false) {
  const response = await fetch('/api/action', { method: 'POST', headers, body: JSON.stringify(payload), keepalive, signal: keepalive ? undefined : AbortSignal.timeout(payload.action === 'gemini_analyze' ? 48000 : 28000) });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `Station error ${response.status}`);
  return result;
}
async function action(action, extra = {}) {
  if (pending && action !== 'stop' && action !== 'release') return;
  window.dispatchEvent(new CustomEvent('rua-operator-action', {detail:{action}}));
  const isMotion = !['stop', 'release'].includes(action);
  geminiProposal = null; geminiEpoch += 1;
  if (isMotion) pending = true;
  showError(''); renderButtons();
  try {
    const result = await api({ action, revision: arm?.revision, speed: Number($('speed').value), ...extra });
    if (result.outcome && result.outcome !== 'completed') showError(`${result.outcome}: ${result.detail || 'Inspect the arm before retrying.'}`);
    if (result.record) $('record').textContent = JSON.stringify(result.record, null, 2);
    await poll();
  } catch (error) { showError(error.message); }
  finally { if (isMotion) pending = false; renderButtons(); }
}
let polling = false;
async function poll() {
  if (polling) return;
  polling = true;
  try {
    const response = await fetch('/api/state', { headers: { 'X-Session': session }, signal: AbortSignal.timeout(2000) });
    const next = await response.json();
    if (!response.ok) throw new Error(next.error || 'Station unavailable');
    data = next; arm = data.station.arms.find(a => a.arm === 'arm'); lastFeedback = Date.now();
    window.dispatchEvent(new Event('rua-state'));
    const learning = data.gemini?.learning;
    if (learning) {
      $('learning-status').textContent = `Experience memory · ${learning.episodes} actions · ${learning.lessons} recorded lesson${learning.lessons === 1 ? '' : 's'}`;
      $('learning-history').textContent = JSON.stringify(learning.recent || [], null, 2);
      $('learning-latest').textContent = learning.latest ? JSON.stringify(learning.latest, null, 2) : 'No executed experience in this operator session.';
    }
    $('mode').textContent = arm?.fault ? 'Fault' : arm?.mode || 'No arm';
    $('mode').className = 'badge' + (arm?.mode === 'holding' ? ' live' : '');
    if (arm) {
      arm.measured_joints.forEach((value, index) => { $(`joint-${index}`).textContent = `${(value * 180 / Math.PI).toFixed(1)}°`; });
      $('opening').textContent = arm.gripper_opening == null ? '—' : `${Math.round(arm.gripper_opening * 100)}%`;
      $('tool').textContent = arm.tool ? arm.tool.position.map((value, index) => `${['X','Y','Z'][index]} ${(value * 1000).toFixed(0)}`).join('  ·  ') + ' mm' : '—';
    }
    $('notice').textContent = data.notice;
    $('connection').textContent = arm?.mode === 'disconnected' ? 'Arm disconnected · restore USB feedback before capture or motion' : data.owner ? 'You have manual control · browser heartbeat active' : data.controlled ? 'Another panel has control' : data.station.lease ? `Control held by ${data.station.lease.label}` : 'Connected · enable to take manual control';
    if (data.result) $('record').textContent = JSON.stringify(data.result.record, null, 2);
    if (arm?.fault || arm?.active_trip || arm?.interlocks.length) showError(arm.fault || arm.active_trip || JSON.stringify(arm.interlocks));
  } catch (error) { lastFeedback = 0; $('connection').textContent = 'Station disconnected'; $('mode').textContent = 'Offline'; showError(error.message); }
  finally { polling = false; renderButtons(); }
}
async function camera() {
  try {
    const response = await fetch(`/api/camera?t=${Date.now()}`, { signal: AbortSignal.timeout(2000) });
    if (!response.ok) throw new Error('Camera unavailable');
    const blob = await response.blob();
    const url = URL.createObjectURL(blob);
    await new Promise((resolve, reject) => { const image = new Image(); image.onload = resolve; image.onerror = reject; image.src = url; });
    $('camera').src = url;
    if (cameraURL) URL.revokeObjectURL(cameraURL);
    cameraURL = url; cameraGood = Date.now();
    $('camera').classList.remove('stale'); $('camera-placeholder').hidden = true;
    $('camera-status').textContent = 'Live'; $('camera-status').className = 'badge live';
    $('camera-detail').textContent = `Updated ${new Date().toLocaleTimeString()}`;
  } catch (error) {
    $('camera').classList.add('stale'); $('camera-placeholder').hidden = false;
    $('camera-placeholder').textContent = 'Wrist camera unavailable · check USB camera';
    $('camera-status').textContent = 'Offline'; $('camera-status').className = 'badge warn';
    $('camera-detail').textContent = cameraGood ? 'Last frame is stale' : 'No live frame';
  } finally { setTimeout(camera, 250); }
}
document.querySelectorAll('[data-joint]').forEach(button => button.addEventListener('click', () => action('jog', { joint: Number(button.dataset.joint), delta: Number(button.dataset.sign) * Number($('step').value) })));
document.querySelectorAll('[data-gripper]').forEach(button => button.addEventListener('click', () => action('gripper', { delta: Number(button.dataset.gripper) })));
$('enable').addEventListener('click', () => action('enable'));
$('stop').addEventListener('click', () => action('stop'));
$('release').addEventListener('click', () => action('release'));
$('disable').addEventListener('click', () => $('support-dialog').showModal());
$('support-dialog').addEventListener('close', () => { if ($('support-dialog').returnValue === 'confirm') action('disable', { supported: true }); });
$('gemini-analyze').addEventListener('click', async () => {
  const epoch = ++geminiEpoch;
  geminiBusy = true; geminiProposal = null; showError(''); renderButtons();
  $('gemini-status').textContent = 'Gemini is inspecting the camera views and arm feedback…';
  try {
    const proposal = await api({action:'gemini_analyze', task:$('gemini-task').value,
      model:$('gemini-model').value, cameras:$('gemini-cameras').value.split(',').map(x => x.trim()).filter(Boolean)});
    if (epoch !== geminiEpoch) { $('gemini-status').textContent = 'Decision canceled by an operator action. Ask Gemini again.'; return; }
    geminiProposal = {...proposal, expiresAt:Date.now() + Math.max(0, 45 - proposal.captured_age_seconds) * 1000};
    $('gemini-decision').textContent = JSON.stringify({model:proposal.model, ...proposal.decision, execution_blockers:proposal.blockers}, null, 2);
    $('gemini-status').textContent = proposal.blockers.length ? proposal.blockers.join(' ') :
      ['observe', 'request_view', 'finish'].includes(proposal.decision.action.kind) ? proposal.decision.action.reason :
      'Proposal ready. Enable manual control to run this one step. Keep the workspace clear until it finishes.';
  } catch (error) { $('gemini-status').textContent = error.message; showError(error.message); }
  finally { geminiBusy = false; renderButtons(); }
});
$('gemini-execute').addEventListener('click', async () => {
  if (!geminiProposal || $('gemini-execute').disabled) return;
  const proposal = geminiProposal, epoch = geminiEpoch;
  geminiProposal = null; geminiBusy = true; pending = true; renderButtons();
  $('gemini-status').textContent = 'Rechecking feedback, camera views and RUA preview before execution…';
  try {
    const result = await api({action:'gemini_execute', proposal_id:proposal.proposal_id});
    $('gemini-status').textContent = epoch === geminiEpoch ? `Gemini step: ${result.outcome}. Ask again for a fresh next step.` : 'Stopped by operator.';
    $('gemini-decision').textContent = JSON.stringify({model:proposal.model, decision:proposal.decision, execution:result}, null, 2);
    await poll();
  } catch (error) { $('gemini-status').textContent = error.message; showError(error.message); }
  finally { geminiBusy = false; pending = false; renderButtons(); }
});
document.querySelectorAll('[data-verdict]').forEach(button => button.addEventListener('click', async () => {
  const episode = data?.gemini?.learning?.latest;
  if (!episode) return;
  try {
    await api({action:'learning_feedback', episode_id:episode.id, verdict:button.dataset.verdict, note:$('learning-note').value});
    $('learning-note').value = ''; await poll();
  } catch (error) { showError(error.message); }
}));
document.addEventListener('keydown', event => { if (event.key === 'Escape' || (event.code === 'Space' && !['SELECT','BUTTON','INPUT','TEXTAREA'].includes(event.target.tagName) && !event.target.isContentEditable)) { event.preventDefault(); if (!event.repeat) action('stop'); } });
function releaseOnLeave() {
  if (data?.owner && !releasePending) { releasePending = true; api({ action: 'release' }, true).catch(() => {}).finally(() => { releasePending = false; }); }
}
window.addEventListener('pagehide', releaseOnLeave);
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseOnLeave(); });
setInterval(() => { if (data?.owner && !document.hidden) api({ action: 'heartbeat' }).catch(() => { lastFeedback = 0; renderButtons(); }); }, 400);
setInterval(poll, 300); setInterval(renderButtons, 200);
poll(); camera();
