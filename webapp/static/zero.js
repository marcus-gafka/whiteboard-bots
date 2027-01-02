// Brings the marker to the bottom left of the drawing area with the jog keys,
// and records that as zero (pen home), where every drawing starts.
let justSet = false;

function describe(run) {
  if (!run) return "The app isn't running.";
  if (isJog(run)) return run.state === "connecting" ? "Connecting to the robot…" : "The marker isn't at zero. Bring it to the ★, then set zero.";
  if (ACTIVE.has(run.state)) return "The robot is busy. Wait for it to finish or stop it first.";
  if (justSet) return "Zero is set. The robot is ready to draw.";
  if (run.at_home) return "The app assumes the marker is at zero. Check that it really is before drawing.";
  return "The marker isn't at zero. Bring it to the ★, then set zero.";
}

function render(run) {
  if (!run || ACTIVE.has(run.state) || !run.at_home) justSet = false;
  $("state").textContent = describe(run);
  $("setZero").disabled = isBusy(run) || run.state === "connecting";
}

$("setZero").onclick = async () => {
  justSet = await endJog("/api/run/mark-home");
  poll();
};

(async () => {
  await startJog(render);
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
