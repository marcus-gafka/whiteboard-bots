// Draws by hand: the jog keys turn the spools, and the picture shows the pen
// and the line it has drawn since the page opened.
const FOLLOW_MS = 80;
let picture = null, line = [], following = false;

async function showPosition() {
  let view;
  try { view = await api("GET", "/api/run/position"); }
  catch (e) { $("where").textContent = last ? e.message : "The app isn't running"; return; }
  const old = picture, { pose } = view;
  picture = drawPosition(picture, view);
  if (old !== picture) line = [];   // a new picture
  if (!pose) return;
  const [x, y] = pose, end = line.at(-1);
  if (!end || dist(end, [x, y]) > 0.001) line.push([x, y]);
  picture.trail.setAttribute("points", ptsAttr(line));
  $("where").textContent = last?.state === "connecting" ? "Connecting to the robot…" : `Pen: (${fmtNum(x)}, ${fmtNum(y)}) in from home`;
}

// Keeps up with the pen for as long as the robot is moving.
async function follow() {
  if (following) return;
  following = true;
  do {
    await showPosition();
    await new Promise(r => setTimeout(r, FOLLOW_MS));
  } while (last && ACTIVE.has(last.state));
  await showPosition();
  following = false;
}

$("home").onclick = () => endJog("/api/run/home", { port: $("port").value });
$("clear").onclick = () => { line = line.slice(-1); picture?.trail.setAttribute("points", ptsAttr(line)); };

startJog((run) => {
  $("home").disabled = isBusy(run) || run.at_home || run.state === "connecting" || !$("port").value;
  follow();
});
