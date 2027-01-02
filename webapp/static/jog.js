// Turning the spools by hand, like an Etch A Sketch, for the Set zero and
// Manual mode pages. Fills in #jog, whose data-kind tells the server which.
const JOG = $("jog").dataset.kind;
$("jog").innerHTML = `
  <label class="field">Jog speed (RPM)
    <input id="speed" type="text" inputmode="decimal" autocomplete="off" value="10" title="Speed of the spool. Lower it for small moves">
  </label>
  <div class="jog" title="Hold to turn, seen from the front">
    <div role="group" aria-label="Left spool"><span>Left spool</span>
      <button data-key="a" aria-label="Left spool counterclockwise (A)" title="Lets string out">↺ A</button>
      <button data-key="d" aria-label="Left spool clockwise (D)" title="Winds string in">↻ D</button>
    </div>
    <div role="group" aria-label="Right spool"><span>Right spool</span>
      <button data-key="arrowleft" aria-label="Right spool counterclockwise (left arrow)" title="Winds string in">↺ ←</button>
      <button data-key="arrowright" aria-label="Right spool clockwise (right arrow)" title="Lets string out">↻ →</button>
    </div>
  </div>
`;
const KEYS = { a: ["left", -1], d: ["left", 1], arrowleft: ["right", -1], arrowright: ["right", 1] };   // 1 is clockwise
const REPEAT_MS = 200;   // the robot stops if the page goes quiet
const jogs = [...document.querySelectorAll(".jog button")];
const held = new Set();
let sending = false, ending = false, last = null, renderPage = () => {};

const isJog = (run) => !!run && ACTIVE.has(run.state) && run.meta.kind === JOG;
// Nothing can be asked of the robot: it's doing something else, or the app isn't running.
const isBusy = (run) => !run || ending || (ACTIVE.has(run.state) && !isJog(run));

function showJog(run) {
  last = run;
  if (run?.meta.kind === JOG && run.state === "error") showError(run.error);
  for (const id of ["port", "refreshPorts"]) $(id).disabled = !!run && ACTIVE.has(run.state);
  for (const b of jogs) b.disabled = isBusy(run) || !$("port").value;
  return renderPage(run);
}
const { poll, act } = watchRun(showJog);
// Call once the page is ready; `render` gets each run status.
async function startJog(render) {
  renderPage = render;
  await loadPorts();
  poll();
}
// Lets go of the keys, then sends a command that ends the jog. Says if it worked.
async function endJog(path, body) {
  release();
  ending = true;
  showJog(last);
  while (sending) await new Promise(r => setTimeout(r, 10));
  const done = await act(path, body);
  ending = false;
  poll();
  return done;
}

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
      const rpm = Number($("speed").value);
      if (!(rpm > 0)) throw new Error("Jog speed must be a number more than 0.");
      const run = await api("POST", "/api/run/jog", { kind: JOG, port: $("port").value, rpm, ...turn, press });
      sent = turn;
      showJog(run);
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
  if (!(key in KEYS) || e.ctrlKey || e.metaKey || e.altKey || e.target.closest?.("select, input")) return;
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
$("speed").onkeydown = (e) => { if (e.key === "Enter") $("speed").blur(); };
// Leaving the page frees the robot for the others straight away.
window.addEventListener("pagehide", () => { if (isJog(last)) fetch("/api/run/stop", { method: "POST", keepalive: true }); });
$("refreshPorts").onclick = async () => { await loadPorts(); poll(); };
