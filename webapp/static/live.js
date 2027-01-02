// Step 3: the only place a trajectory is sent to the robot. Pick a saved
// trajectory and point count (the same choices as the robot preview), a port,
// and start / pause / stop the run. The picture shows the marker where the
// last move the robot confirmed left it.
let run = null;          // last /api/run status
let picture = null;      // the board on screen: { key, robot, marker }

async function init() {
  const q = new URLSearchParams(location.search);
  try {
    const list = await api("GET", "/api/trajectories");
    fillTrajectorySelect($("trajectory"), list, q.get("t"));
    if (!list.length) showError("No saved trajectories yet. Create one in the Trajectory generator.", "runError");
  } catch (e) { showError("Could not reach the server.", "runError"); }
  if (q.get("points") !== null) $("points").value = q.get("points");
  await loadPorts("runError");
  poll();
}

$("refreshPorts").onclick = async () => { await loadPorts("runError"); poll(); };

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

async function renderRun(status) {
  run = status;
  const s = run;
  const active = !!s && ACTIVE.has(s.state);
  const showBox = !!s && s.state !== "idle";
  $("runBox").hidden = !showBox;
  if (showBox) {
    const what = s.meta.kind === "home" ? "Returning home" : s.meta.name;
    $("runState").textContent = (s.state === "done" && { home: "At home", start: "At the start" }[s.meta.kind]) || s.state;
    $("runCount").textContent = `${what} · ${s.index.toLocaleString()} / ${s.total.toLocaleString()}`;
    $("runBar").style.width = s.total ? `${(100 * s.index / s.total).toFixed(1)}%` : "0";
  }
  if (s?.state === "error") showError(s.error, "runError");

  const notHome = s && !s.at_home && !active;
  const moved = notHome && s.state === "done" && s.meta.kind === "start";      // waiting at a drawing's first point
  const atStart = moved && s.meta.trajectory === $("trajectory").value;
  $("homeBox").hidden = !notHome;
  $("markHome").hidden = moved;
  if (atStart) $("homeText").textContent = "The pen is at the drawing's first point. Take the cap off, then press Start drawing.";
  else if (moved) $("homeText").textContent = `The pen is at the first point of “${s.meta.name}”. Choose that drawing again, or return the pen home.`;
  else if (notHome) $("homeText").textContent =
    `The pen isn't at home (${s.meta.kind === "jog" ? "it was jogged and zero hasn't been set" : `the last run ${s.state === "done" ? "ended at the drawing's last point" : "didn't finish"}`}). ` +
    `A new drawing assumes it starts at home.`;

  $("runStart").hidden = active;
  $("toStart").hidden = active;
  const ready = $("port").value && $("trajectory").value;
  $("toStart").disabled = notHome || !ready;
  $("runStart").disabled = (notHome && !atStart) || !ready;
  $("runPause").hidden = !active || s.meta.kind === "firmware" || s.state === "connecting" || s.state === "stopping";
  $("runPause").textContent = s?.state === "paused" ? "Resume" : "Pause";
  $("runStop").hidden = !active || s.meta.kind === "firmware";
  $("runStop").disabled = s?.state === "stopping";
  for (const id of ["port", "refreshPorts", "runHome", "markHome", "trajectory", "points"])
    $(id).disabled = active;
  await showPosition();
}

const { poll, act } = watchRun(renderRun, "runError");
const portBody = () => ({ port: $("port").value });
const drawing = () => ({ trajectory: $("trajectory").value, points: $("points").value ? Number($("points").value) : null, ...portBody() });
$("toStart").onclick = () => act("/api/run/to-start", drawing());
$("runStart").onclick = () => act("/api/run", drawing());
$("trajectory").onchange = () => poll();
$("runPause").onclick = () => act(run?.state === "paused" ? "/api/run/resume" : "/api/run/pause");
$("runStop").onclick = () => act("/api/run/stop");
$("runHome").onclick = () => act("/api/run/home", portBody());
$("markHome").onclick = () => act("/api/run/mark-home");

init();
