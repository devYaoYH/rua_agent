// Exercise keyboard routing without commanding a robot or relying on a browser.
const { test } = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");

function harness() {
  const elements = new Map(), requests = [];
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      id, readyState: 0, currentTime: 0, value: id === "jog-size" ? "3" : "", dataset: {}, style: {}, listeners: {},
      classList: { toggle() {}, add() {}, remove() {} },
      getContext() { return { drawImage() {} }; },
      addEventListener(name, handler) { this.listeners[name] = handler; },
      setAttribute() {}, focus() {}, pause() {}, load() {},
    });
    return elements.get(id);
  }
  const telemetry = { mode: "holding", revision: 42, joints_degrees: Object.fromEntries(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"].map(name => [name, 0])), gripper_opening: .5, tool_m: [0, 0, .1] };
  const context = vm.createContext({
    document: { getElementById: element, querySelectorAll: () => [] },
    window: { location: { search: "" } }, URLSearchParams, console,
    setInterval() {}, requestAnimationFrame() {},
    fetch: async (url, options) => {
      if (url === "/api/control") {
        requests.push(JSON.parse(options.body));
        return { ok: true, json: async () => ({ ok: true, result: { completed: true } }) };
      }
      if (url === "/api/control/state") return { ok: true, json: async () => ({ ok: true, result: telemetry }) };
      return { ok: true, json: async () => ({ revision: 0, messages: [], events: [], submissions: [], api_configured: true, mcp_connected: true, busy: false }) };
    },
  });
  vm.runInContext(fs.readFileSync(path.join(__dirname, "../demo/web/app.js"), "utf8"), context);
  vm.runInContext("manualLive = true; state = {busy: false, revision: 0}; controlState = {mode: 'holding', revision: 42, gripper_opening: .5, tool_m: [0,0,.1]};", context);
  async function key(key, { repeat = false, input = false } = {}) {
    let prevented = false;
    await element("manual-panel").listeners.keydown({ key, repeat, target: { matches: () => input }, preventDefault() { prevented = true; } });
    await new Promise(setImmediate);
    return prevented;
  }
  return { key, requests, context };
}

test("arrows route named-joint movement through MCP-backed HTTP", async () => {
  const h = harness();
  await h.key("ArrowRight");
  assert.deepEqual(h.requests[0], { tool: "robotics_jog_joint", arguments: { joint: "shoulder_pan", direction: "positive", degrees: 3, expected_revision: 42, target: "simulation" } });
});

test("joint selection and gripper arrows preserve channel meaning", async () => {
  const h = harness();
  for (let i = 0; i < 5; i++) await h.key("ArrowDown");
  await h.key("ArrowLeft");
  assert.equal(h.requests.length, 1);
  assert.equal(h.requests[0].tool, "robotics_set_gripper");
  assert.equal(h.requests[0].arguments.opening, .4);
});

test("autorepeat and form input never queue movement", async () => {
  const h = harness();
  await h.key("ArrowRight", { repeat: true });
  assert.equal(await h.key("ArrowRight", { input: true }), false);
  assert.equal(h.requests.length, 0);
});

test("Escape remains available during an in-progress command", async () => {
  const h = harness();
  vm.runInContext("controlBusy = true", h.context);
  await h.key("ArrowRight");
  await h.key("Escape");
  assert.equal(h.requests.length, 1);
  assert.equal(h.requests[0].tool, "robotics_control_stop");
});
