// Turns the spools by hand, like an Etch A Sketch, to bring the marker to the
// bottom left of the drawing area, and records that as zero (pen home), where
// every drawing starts.
const KEYS = { a: ["left", -1], d: ["left", 1], arrowleft: ["right", -1], arrowright: ["right", 1] };   // 1 is clockwise
const REPEAT_MS = 200;   // the robot stops if the page goes quiet
const jogs = [...document.querySelectorAll(".jog button")];
const held = new Set();
let justSet = false, sending = false, setting = false, last = null;

const isJog = (run) => !!run && ACTIVE.has(run.state) && run.meta.kind === "jog";

function describe(run) {
  if (!run) return "The app isn't running.";
  if (isJog(run)) return run.state === "connecting" ? "Connecting to the robot…" : "Zero isn't set. Bring the marker to the ★, then set zero.";
  if (ACTIVE.has(run.state)) return "The robot is busy. Wait for it to finish or stop it first.";
  if (justSet) return "Zero is set. The robot is ready to draw.";
  if (run.at_home) return "The app assumes the marker is at zero. Check that it really is before drawing.";
  return "Zero isn't set. Bring the marker to the ★, then set zero.";
}

function render(run) {
  last = run;
  const active = !!run && ACTIVE.has(run.state), busy = !run || (active && !isJog(run));
  if (!run || active || !run.at_home) justSet = false;
  $("state").textContent = describe(run);
  if (run?.meta.kind === "jog" && run.state === "error") showError(run.error);
  $("setZero").disabled = busy || setting || run.state === "connecting";
  for (const id of ["port", "refreshPorts"]) $(id).disabled = active;
  for (const b of jogs) b.disabled = busy || setting || !$("port").value;
}
const { poll, act } = watchRun(render);

// Sends the held keys: at once when they change, and repeatedly while any is down.
async function sendKeys() {
  if (sending) return;
  sending = true;
  const turning = () => {
    const turn = { left: 0, right: 0 };
    for (const key of held) turn[KEYS[key][0]] += KEYS[key][1];
    return turn;
  };
  const moving = (turn) => !!(turn.left || turn.right);
  let sent = { left: 0, right: 0 }, press = false;
  try {
    for (;;) {
      const turn = turning(), changed = turn.left !== sent.left || turn.right !== sent.right;
      if (!changed && !moving(turn)) break;
      press ||= changed && moving(turn);
      const run = await api("POST", "/api/run/jog", { port: $("port").value, speed: Number($("speed").value), ...turn, press });
      sent = turn;
      render(run);
      press = false;
      if (run.state === "error") release();
      else if (!isJog(run)) press = true;   // the connection had just closed: open it again
      const next = Date.now() + REPEAT_MS;
      while (Date.now() < next && JSON.stringify(turning()) === JSON.stringify(sent)) await new Promise(r => setTimeout(r, 10));
    }
  } catch (e) { release(); showError(e.message); }
  finally { sending = false; poll(); }
}
function press(key) {
  const b = jogs.find(b => b.dataset.key === key);
  if (b.disabled || held.has(key)) return;
  showError("");
  held.add(key);
  b.classList.add("held");
  sendKeys();
}
function release(key) {
  for (const k of key ? [key] : [...held]) {
    held.delete(k);
    jogs.find(b => b.dataset.key === k).classList.remove("held");
  }
}
window.addEventListener("keydown", (e) => {
  const key = e.key.toLowerCase();
  if (!(key in KEYS) || e.ctrlKey || e.metaKey || e.altKey || e.target.closest?.("select")) return;
  e.preventDefault();
  if (!e.repeat) press(key);
});
window.addEventListener("keyup", (e) => { const key = e.key.toLowerCase(); if (key in KEYS) release(key); });
window.addEventListener("blur", () => release());
for (const b of jogs) {
  b.onpointerdown = (e) => { if (e.button === 0) { b.setPointerCapture(e.pointerId); press(b.dataset.key); } };
  b.onpointerup = b.onpointercancel = b.onlostpointercapture = () => release(b.dataset.key);
}
for (const id of ["port", "speed"]) $(id).addEventListener("change", () => $(id).blur());   // so the keys jog again
// Leaving the page frees the robot for the others straight away.
window.addEventListener("pagehide", () => { if (isJog(last)) fetch("/api/run/stop", { method: "POST", keepalive: true }); });

$("setZero").onclick = async () => {
  release();
  setting = true;
  render(last);
  while (sending) await new Promise(r => setTimeout(r, 10));
  const done = await act("/api/run/mark-home");
  setting = false;
  justSet = done;
  poll();
};

$("refreshPorts").onclick = async () => { await loadPorts(); poll(); };

(async () => {
  await loadPorts();
  poll();
  try {
    const { board: b, setup } = await api("GET", "/api/setup");
    $("zero").value = `(${fmtNum(setup.draw_offset_x)}, ${fmtNum(setup.draw_offset_y)}) in`;
    const { svg, g, sw } = makeView(boardBounds(b));
    drawBoard(g, b, sw);
    makeRobot(g, b.robot, sw);
    addHome(svg, b.start, sw);
    $("stage").replaceChildren(svg);
  } catch (e) { showError(e.message); }
})();
