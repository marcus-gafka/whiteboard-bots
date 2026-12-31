// Builds the Arduino firmware and uploads it to the board. With the simulated
// port it only builds, to check that the firmware compiles.
const simulated = (port) => port === "simulated";

function describe(run) {
  if (!run) return "The app isn't running";
  const mine = run.meta.kind === "firmware";
  if (ACTIVE.has(run.state)) return !mine ? "The robot is busy. Wait for it to finish or stop it first."
    : run.index === 0 ? "Building the firmware…" : "Uploading. Don't unplug the board…";
  if (!mine) return "Ready";
  if (run.state !== "done") return "The firmware wasn't uploaded";
  return simulated(run.meta.port) ? "The firmware builds. No board was chosen, so nothing was uploaded."
    : "Uploaded. Set zero before drawing.";
}

function render(run) {
  const active = !!run && ACTIVE.has(run.state), mine = run?.meta.kind === "firmware";
  $("state").textContent = describe(run);
  $("bar").style.width = mine && run.total ? `${100 * run.index / run.total}%` : "0";
  if (mine && run.state === "error") showError(run.error);
  showButton();
  $("upload").disabled = !run || active || !$("port").value;
  for (const id of ["port", "refreshPorts", "board"]) $(id).disabled = active;
}
function showButton() { $("upload").textContent = simulated($("port").value) ? "Build only (no board chosen)" : "Upload"; }

const { poll, act } = watchRun(render);
$("port").onchange = showButton;
$("refreshPorts").onclick = async () => { await loadPorts(); poll(); };
$("upload").onclick = () => act("/api/firmware", { port: $("port").value, board: $("board").value });

loadPorts().then(poll);
