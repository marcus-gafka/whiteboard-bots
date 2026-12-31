// Jogs the marker to the bottom left of the drawing area and records that as
// zero (pen home), where every drawing starts.
const jogs = [...document.querySelectorAll(".jog button")];
let pollTimer = 0, justSet = false;

function describe(run) {
  if (!run) return "The app isn't running.";
  if (ACTIVE.has(run.state)) return run.meta.kind === "jog" ? "Jogging…" : "The robot is busy. Wait for it to finish or stop it first.";
  if (justSet) return "Zero is set. The robot is ready to draw.";
  if (run.at_home) return "The app assumes the marker is at zero. Check that it really is before drawing.";
  return "Zero isn't set. Jog the marker to the ★, then set zero.";
}

function render(run) {
  const active = !!run && ACTIVE.has(run.state);
  if (!run || active || !run.at_home) justSet = false;
  $("state").textContent = describe(run);
  if (run?.meta.kind === "jog" && run.state === "error") showError(run.error);
  for (const b of [...jogs, $("setZero")]) b.disabled = !run || active;
  for (const id of ["port", "refreshPorts"]) $(id).disabled = active;
  for (const b of jogs) b.disabled ||= !$("port").value;
}

async function poll() {
  clearTimeout(pollTimer);
  let run = null;
  try { run = await api("GET", "/api/run"); } catch { /* shown as not running */ }
  render(run);
  clearTimeout(pollTimer);
  pollTimer = setTimeout(poll, run && ACTIVE.has(run.state) ? 200 : 2000);
}

async function act(path, body) {
  showError("");
  for (const b of [...jogs, $("setZero")]) b.disabled = true;
  let ok = true;
  try { await api("POST", path, body); }
  catch (e) { ok = false; showError(e.message); }
  if (ok && path.endsWith("mark-home")) justSet = true;
  poll();
}
for (const b of jogs) b.onclick = () => {
  const d = Number($("distance").value);
  act("/api/run/jog", { port: $("port").value, dx: d * b.dataset.x, dy: d * b.dataset.y });
};
$("setZero").onclick = () => act("/api/run/mark-home");

async function loadPorts() {
  try { await fillPortSelect($("port")); }
  catch (e) { showError(e.message); }
}
$("refreshPorts").onclick = loadPorts;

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
