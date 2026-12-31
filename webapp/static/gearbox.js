// Spins one or both spool gearboxes back and forth to check a new build.
const INPUTS = ["port", "refreshPorts", "revs", "rpm", "cycles", "motors"];
let pollTimer = 0;

async function loadPorts() {
  try { await fillPortSelect($("port")); }
  catch (e) { showError(e.message); }
}

async function poll() {
  clearTimeout(pollTimer);
  let run = null;
  try { run = await api("GET", "/api/run"); } catch { /* shown as disconnected */ }
  render(run);
  pollTimer = setTimeout(poll, run && ACTIVE.has(run.state) ? 300 : 2000);
}

function describe(run) {
  if (!run) return "The app isn't running";
  if (ACTIVE.has(run.state) && run.meta.kind !== "gearbox") return "The robot is busy drawing";
  if (run.meta.kind !== "gearbox") return "Ready";
  const cycles = run.total / 2;
  switch (run.state) {
    case "connecting": return "Connecting…";
    case "running": return `${run.index % 2 ? "Backward" : "Forward"} · cycle ${Math.min(cycles, Math.floor(run.index / 2) + 1)} of ${cycles}`;
    case "paused": return "Pausing at the end of this stroke";
    case "stopping": return "Stopping…";
    case "stopped": return "Stopped";
    case "done": return `Finished ${cycles} cycle${cycles === 1 ? "" : "s"}`;
    default: return "Test failed";
  }
}

function render(run) {
  const active = !!run && ACTIVE.has(run.state), mine = run?.meta.kind === "gearbox";
  $("state").textContent = describe(run);
  $("bar").style.width = mine && run.total ? `${100 * run.index / run.total}%` : "0";
  if (mine && run.state === "error") showError(run.error);
  $("start").hidden = active;
  $("start").disabled = !run;
  $("stop").hidden = !active;
  $("stop").disabled = run?.state === "stopping";
  for (const id of INPUTS) $(id).disabled = active;
}

async function act(path, body) {
  showError("");
  try { await api("POST", path, body); }
  catch (e) { showError(e.message); }
  poll();
}
$("refreshPorts").onclick = loadPorts;
$("start").onclick = () => act("/api/gearbox", {
  port: $("port").value, spool_revs: Number($("revs").value), spool_rpm: Number($("rpm").value),
  cycles: Number($("cycles").value), motors: $("motors").value });
$("stop").onclick = () => act("/api/run/stop");

(async () => {
  try {
    const { microsteps, spool_ratio } = (await api("GET", "/api/setup")).setup;
    $("fromSetup").textContent = `From Robot setup: ${microsteps === 1 ? "full step" : `1/${microsteps}`} microstepping, `
      + `spool ratio ${fmtNum(spool_ratio)} : 1.`;
  } catch (e) { showError(e.message); }
})();
loadPorts();
poll();
