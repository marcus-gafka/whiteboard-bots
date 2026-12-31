// Step 3: the only place a trajectory is sent to the robot. Pick a saved
// trajectory and point count (the same choices as the robot preview), a port,
// and start / pause / stop the run. The picture shows the marker where the
// last move the robot confirmed left it.
let run = null;          // last /api/run status
let pollTimer = 0;
let picture = null;      // the board on screen: { key, robot, marker }

async function init() {
  const q = new URLSearchParams(location.search);
  try {
    const list = await api("GET", "/api/trajectories");
    fillTrajectorySelect($("trajectory"), list, q.get("t"));
    if (!list.length) showError("No saved trajectories yet. Create one in the Trajectory generator.", "runError");
  } catch (e) { showError("Could not reach the server.", "runError"); }
  if (q.get("points") !== null) $("points").value = q.get("points");
  await loadPorts();
  pollRun();
}

async function loadPorts() {
  try { await fillPortSelect($("port")); }
  catch (e) { showError(e.message, "runError"); }
  renderRun();
}
$("refreshPorts").onclick = loadPorts;

// Polls quickly while a run is active, slowly otherwise (a run may be started
// or finish elsewhere).
async function pollRun() {
  clearTimeout(pollTimer);
  try { run = await api("GET", "/api/run"); } catch { run = null; }
  renderRun();
  await showPosition();
  clearTimeout(pollTimer);
  pollTimer = setTimeout(pollRun, run && ACTIVE.has(run.state) ? 300 : 2000);
}

async function showPosition() {
  let view;
  try { view = await api("GET", "/api/run/position"); }
  catch (e) { $("where").textContent = run ? e.message : "The app isn't running"; return; }
  const { board: b, pose } = view, key = JSON.stringify(b);
  if (picture?.key !== key) {   // first time, or the robot setup changed
    const { svg, g, sw } = makeView(boardBounds(b));
    drawBoard(g, b, sw);
    const robot = makeRobot(g, b.robot, sw);
    const marker = el("circle", { r: sw * 4, fill: "var(--accent)" }, g);
    addHome(svg, b.start, sw);
    $("stage").replaceChildren(svg);
    picture = { key, robot, marker };
  }
  picture.robot.set(pose);
  picture.marker.setAttribute("visibility", pose ? "visible" : "hidden");
  if (!pose) return;
  picture.marker.setAttribute("cx", pose[0]);
  picture.marker.setAttribute("cy", pose[1]);
  $("where").textContent = `Marker ${run?.at_home ? "assumed at home" : "last confirmed"}: (${fmtNum(pose[0])}, ${fmtNum(pose[1])}) in from home`;
}

function renderRun() {
  const s = run;
  const active = !!s && ACTIVE.has(s.state);
  const showBox = !!s && s.state !== "idle";
  $("runBox").hidden = !showBox;
  if (showBox) {
    const what = s.meta.kind === "home" ? "Returning home" : s.meta.name;
    $("runState").textContent = s.state === "done" && s.meta.kind === "home" ? "At home" : s.state;
    $("runCount").textContent = `${what} · ${s.index.toLocaleString()} / ${s.total.toLocaleString()}`;
    $("runBar").style.width = s.total ? `${(100 * s.index / s.total).toFixed(1)}%` : "0";
  }
  if (s?.state === "error") showError(s.error, "runError");

  const notHome = s && !s.at_home && !active;
  $("homeBox").hidden = !notHome;
  if (notHome) $("homeText").textContent =
    `The pen isn't at home (${s.meta.kind === "jog" ? "it was jogged and zero hasn't been set" : `the last run ${s.state === "done" ? "ended at the drawing's last point" : "didn't finish"}`}). ` +
    `A new drawing assumes it starts at home.`;

  $("runStart").hidden = active;
  $("runStart").disabled = notHome || !$("port").value || !$("trajectory").value;
  $("runPause").hidden = !active || s.state === "connecting" || s.state === "stopping";
  $("runPause").textContent = s?.state === "paused" ? "Resume" : "Pause";
  $("runStop").hidden = !active;
  $("runStop").disabled = s?.state === "stopping";
  for (const id of ["port", "refreshPorts", "runHome", "markHome", "trajectory", "points"])
    $(id).disabled = active;
}

async function runAction(path, body) {
  try { run = await api("POST", path, body); showError("", "runError"); }
  catch (e) { showError(e.message, "runError"); }
  pollRun();
}
const portBody = () => ({ port: $("port").value });
$("runStart").onclick = () => runAction("/api/run", {
  trajectory: $("trajectory").value,
  points: $("points").value ? Number($("points").value) : null, ...portBody() });
$("runPause").onclick = () => runAction(run?.state === "paused" ? "/api/run/resume" : "/api/run/pause");
$("runStop").onclick = () => runAction("/api/run/stop");
$("runHome").onclick = () => runAction("/api/run/home", portBody());
$("markHome").onclick = () => runAction("/api/run/mark-home");

init();
