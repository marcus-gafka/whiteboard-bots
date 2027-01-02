// Edits the Spooler's geometry. The server works out and checks each edit, so
// the diagram shows exactly what the preview and live pages would use.
const form = $("form"), inputs = [...form.querySelectorAll("input[name], select[name]")];
let saved = null;     // last saved setup
let checkSeq = 0;     // ignore answers to superseded edits
let picture = null;   // the diagram on screen: { view, g, spaces, robot, marker }
let pointer = null;   // where the mouse is over the diagram, in window pixels
let drag = null;      // rectangle being drawn: { from: [x, y] on the board, at: [px, py], moved }

const values = () => Object.fromEntries(inputs.map(i => [i.name, i.value.trim() === "" ? NaN : Number(i.value)]));
const isDirty = (v) => !saved || inputs.some(i => v[i.name] !== saved[i.name]);

function fill(setup) { for (const i of inputs) i.value = setup[i.name]; }

function setSave(canSave) {
  const dirty = isDirty(values());
  $("save").disabled = !canSave || !dirty;
  $("save").textContent = dirty ? "Save" : "Saved";
}

// Moves each label up until it clears the ones before it, so they stay readable
// when origins coincide. The labels must already be on the page to be measured.
function separate(labels) {
  const overlap = (a, b) => a.x < b.x + b.width && b.x < a.x + a.width && a.y < b.y + b.height && b.y < a.y + a.height;
  const placed = [];
  for (const label of labels) {
    let box = label.getBBox(), hit;
    while ((hit = placed.find(b => overlap(box, b)))) {
      label.setAttribute("y", Number(label.getAttribute("y")) - (box.y + box.height - hit.y) * 1.01);
      box = label.getBBox();
    }
    placed.push(box);
  }
}

function show(view) {
  $("idlerDistance").value = `${fmtNum(view.idler_distance)} in`;
  $("fullRatio").value = `${fmtNum(view.full_ratio)} in/motor rev`;
  // Too small for the usual 3 decimals, so 3 significant figures.
  $("tickRatio").value = `${view.tick_ratio.toLocaleString(undefined, { minimumSignificantDigits: 3, maximumSignificantDigits: 3 })} in/tick`;
  $("mountDistance").value = `${fmtNum(view.mount_distance)} in`;
  const b = view.board, bounds = boardBounds(b);
  bounds[3] += (bounds[2] - bounds[0]) * 0.07;   // room for the diameter labels
  const { svg, g, sw } = makeView(bounds);
  drawBoard(g, b, sw);
  const robot = makeRobot(g, b.robot, sw);
  const marker = el("circle", { cx: b.start[0], cy: b.start[1], r: sw * 4, fill: "var(--accent)", "pointer-events": "none" }, g);
  for (const [cx, cy] of view.bad_corners) el("circle", { cx, cy, r: sw * 4, fill: "var(--danger)" }, g);
  // The three workspaces' origins, in the view's (drawing) coordinates.
  const [wx, wy] = b.robot.whiteboard, [ix, iy] = b.robot.idlers[0];
  const spaces = [["Board", "Whiteboard's bottom-left corner", [wx, wy]],
                  ["Drawing", "Drawable area's bottom-left corner", [0, 0]],
                  ["Robot", "Axis of the left idler", [ix, iy]]];
  $("spaces").innerHTML = spaces.map(([name, origin, [x, y]]) =>
    `<tr><td>${name}</td><td>${origin}</td><td>(${fmtNum(x - wx)}, ${fmtNum(y - wy)}) in</td><td><span class="pointer">—</span></td></tr>`).join("");
  const labels = [];
  for (const [name, , [x, y]] of spaces) {
    el("path", { d: `M ${x} ${y + sw * 24} V ${y} H ${x + sw * 24}`, fill: "none", stroke: "var(--accent)",
      "stroke-width": sw * 2 }, g);
    labels.push(addText(svg, [x + sw * 5, y + sw * 6], name, sw * 0.8));
  }
  const [sx, sy, sr] = b.robot.spools[1], ir = b.robot.idlers[1][2];
  [`Idler Ø${fmtNum(2 * ir)}`, `Spool Ø${fmtNum(2 * sr)}`].forEach((text, i) =>
    addText(svg, [sx, sy + sr + sw * (6 + 14 * i)], text, sw * 0.8, { "text-anchor": "middle" }));
  addHome(svg, b.start, sw);
  $("stage").replaceChildren(svg);
  picture = { view, g, spaces, robot, marker };
  followPointer();   // the diagram may have been redrawn under a still mouse
  separate(labels);
  showError(view.problems.join(" "));
  setSave(!view.problems.length);
}

// The strings with the marker at (x, y), as a linkage pose, or null if it
// can't hang there. Same geometry as Spooler._cable and Spooler.ik.
function poseAt(rg, x, y) {
  const leaves = rg.idlers.map(([cx, cy, r], side) => {
    const mirror = side ? -1 : 1, dx = mirror * (x - cx), dy = y - cy;
    if (dy >= -r) return null;
    const angle = Math.atan2(dy, dx) - Math.acos(r / Math.hypot(dx, dy));
    return [cx + mirror * r * Math.cos(angle), cy + r * Math.sin(angle)];
  });
  if (!leaves[0] || !leaves[1] || x <= leaves[0][0] || x >= leaves[1][0]) return null;
  return [x, y, ...leaves[0], x, y, ...leaves[1], ...rg.home.slice(8)];   // spool to idler never moves
}

// Shows the mouse position in each workspace and, over the whiteboard, hangs
// the marker there. Only the picture moves, never the robot.
function followPointer() {
  if (!picture) return;
  const { view: { board: b }, g, spaces, robot, marker } = picture;
  const cells = $("spaces").querySelectorAll(".pointer");
  const p = pointer && new DOMPoint(...pointer).matrixTransform(g.getScreenCTM().inverse());
  spaces.forEach(([, , [x, y]], i) => { cells[i].textContent = p ? `(${fmtNum(p.x - x)}, ${fmtNum(p.y - y)}) in` : "—"; });
  const [x0, y0, x1, y1] = b.robot.whiteboard;
  const over = p && p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1;
  const pose = (over && poseAt(b.robot, p.x, p.y)) || b.robot.home;
  robot.set(pose);
  marker.setAttribute("cx", pose[0]);
  marker.setAttribute("cy", pose[1]);
}

// The mouse on the board (from its bottom-left corner), kept within its edges.
function pointerOnBoard() {
  const { view: { board: b, setup }, g } = picture, [wx, wy] = b.robot.whiteboard;
  const p = new DOMPoint(...pointer).matrixTransform(g.getScreenCTM().inverse());
  const clamp = (v, max) => Math.min(max, Math.max(0, v));
  return [clamp(p.x - wx, setup.board_width), clamp(p.y - wy, setup.board_height)];
}

// Makes the drawable area the rectangle from the drag's start to the mouse.
// Symmetric: the mouse sets one side and the other mirrors it.
function dragTo(symmetric) {
  const [x, y] = pointerOnBoard(), [fx, fy] = drag.from, W = picture.view.setup.board_width;
  const round = (v) => Number(v.toFixed(3));
  const left = round(symmetric ? Math.min(x, W - x) : Math.min(x, fx)), bottom = round(Math.min(y, fy));
  const width = round(symmetric ? W - 2 * left : Math.max(x, fx) - left), height = round(Math.max(y, fy) - bottom);
  if (!(width > 0 && height > 0)) return;
  const box = (name) => form.elements[name];
  box("draw_offset_x").value = left;
  box("draw_offset_y").value = bottom;
  box("draw_width").value = width;
  box("draw_height").value = height;
  check();
}

const stage = $("stage");
stage.onpointerdown = (e) => {
  if (!picture || e.button !== 0) return;
  pointer = [e.clientX, e.clientY];
  drag = { from: pointerOnBoard(), at: pointer, moved: false };
  stage.setPointerCapture(e.pointerId);
};
stage.onpointermove = (e) => {
  pointer = [e.clientX, e.clientY];
  followPointer();
  if (!drag) return;
  drag.moved ||= dist(drag.at, pointer) > 4;   // a plain click changes nothing
  if (drag.moved) dragTo(e.shiftKey);
};
stage.onpointerup = stage.onpointercancel = () => { drag = null; };
stage.onpointerleave = () => { if (!drag) { pointer = null; followPointer(); } };
// Pressing or letting go of Shift takes effect without moving the mouse.
window.onkeydown = window.onkeyup = (e) => { if (e.key === "Shift" && !e.repeat && drag?.moved) dragTo(e.type === "keydown"); };

async function check() {
  const seq = ++checkSeq, v = values();
  setSave(false);
  if (Object.values(v).some(Number.isNaN)) return showError("Every box needs a number.");
  try {
    const view = await api("POST", "/api/setup/check", v);
    if (seq === checkSeq) show(view);
  } catch (e) { if (seq === checkSeq) showError(e.message); }
}

// Sections open when the mouse rests on their heading; the browser closes the
// other one. A click is then only for the keyboard and touch to close with.
for (const summary of form.querySelectorAll("summary")) {
  let timer = 0;
  summary.onpointerenter = (e) => { if (e.pointerType === "mouse") timer = setTimeout(() => { summary.parentElement.open = true; }, 120); };
  summary.onpointerleave = () => clearTimeout(timer);
  summary.onclick = (e) => { if (e.pointerType === "mouse" && summary.parentElement.open) e.preventDefault(); };
}

form.oninput = check;
form.onsubmit = async (e) => {
  e.preventDefault();
  const seq = ++checkSeq;
  $("save").disabled = true;
  try {
    const view = await api("PUT", "/api/setup", values());
    saved = view.setup;
    if (seq === checkSeq) show(view); else check();
  } catch (err) { showError(err.message); setSave(true); }
};
$("full").onclick = () => {
  const box = (name) => form.elements[name];
  box("draw_width").value = box("board_width").value;
  box("draw_height").value = box("board_height").value;
  box("draw_offset_x").value = box("draw_offset_y").value = 0;
  check();
};
// The default robot position, kept relative to the whiteboard's top-left corner.
$("mount").onclick = async () => {
  try {
    const { setup: d } = await api("GET", "/api/setup/defaults");
    const height = values().board_height;
    if (Number.isNaN(height)) return showError("Every box needs a number.");
    form.elements.idler_offset_x.value = d.idler_offset_x;
    form.elements.idler_offset_y.value = Number((height + d.idler_offset_y - d.board_height).toFixed(3));
    check();
  } catch (e) { showError(e.message); }
};
$("defaults").onclick = async () => {
  try { fill((await api("GET", "/api/setup/defaults")).setup); check(); }
  catch (e) { showError(e.message); }
};

(async () => {
  try {
    const view = await api("GET", "/api/setup");
    saved = view.setup;
    fill(saved);
    show(view);
  } catch (e) { showError(e.message); }
})();
