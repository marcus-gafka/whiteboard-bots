// Checks of the web pages in a real (headless) Chrome. Run by test_pages.py:
//   node pages.mjs <app url> <temp folder>
// Prints one JSON object: { test name: "ok" or what went wrong }.
import { spawn } from "node:child_process";
import { readFileSync } from "node:fs";

const [APP, FOLDER] = process.argv.slice(2);
const sleep = (ms) => new Promise(r => setTimeout(r, ms));

// ---------------------------------------------------------------- browser
const chrome = spawn("google-chrome", ["--headless=new", "--remote-debugging-port=0", `--user-data-dir=${FOLDER}/chrome`,
  "--window-size=1300,850", "--no-first-run", "--no-default-browser-check", "about:blank"], { stdio: "ignore" });
process.on("exit", () => chrome.kill());

async function until(check, what, ms = 8000) {
  const end = Date.now() + ms;
  for (;;) {
    let value;
    try { value = await check(); } catch (e) { if (Date.now() > end) throw e; }
    if (value) return value;
    if (Date.now() > end) throw new Error(`timed out: ${what}`);
    await sleep(40);
  }
}
const port = await until(() => readFileSync(`${FOLDER}/chrome/DevToolsActivePort`, "utf8").split("\n")[0], "Chrome to start", 20000);
const target = await until(async () => (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(t => t.type === "page"), "a tab");
const socket = new WebSocket(target.webSocketDebuggerUrl);
await new Promise(r => { socket.onopen = r; });
const waiting = new Map();
let nextId = 0, pageErrors = [];
socket.onmessage = ({ data }) => {
  const m = JSON.parse(data);
  if (m.id) { waiting.get(m.id)(m.result); waiting.delete(m.id); }
  else if (m.method === "Runtime.exceptionThrown") {
    const d = m.params.exceptionDetails;
    pageErrors.push(d.exception?.description || d.text);
  }
};
const send = (method, params = {}) => new Promise(r => { waiting.set(++nextId, r); socket.send(JSON.stringify({ id: nextId, method, params })); });
await send("Runtime.enable");
await send("Page.enable");

// ---------------------------------------------------------------- helpers
// Runs `body` in the page; `return` hands a value back.
async function page(body) {
  const r = await send("Runtime.evaluate", { expression: `(async () => { ${body} })()`, awaitPromise: true, returnByValue: true });
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
  return r.result.value;
}
const text = (id) => page(`return $("${id}").textContent`);
const wait = (condition, ms) => until(() => page(`return !!(${condition})`), condition, ms);
async function open(path, ready) {
  await send("Page.navigate", { url: APP + path });
  await until(() => page(`return document.readyState === "complete" && location.pathname === "${path.split("?")[0]}" && typeof api === "function"`), `${path} to load`);
  if (ready) await wait(ready);
}
const mouse = (type, x, y, modifiers = 0) => send("Input.dispatchMouseEvent",
  { type, x, y, modifiers, button: "left", buttons: type === "mouseReleased" ? 0 : 1, clickCount: 1 });
function equal(actual, expected, what = "") {
  if (JSON.stringify(actual) !== JSON.stringify(expected))
    throw new Error(`${what} expected ${JSON.stringify(expected)}, got ${JSON.stringify(actual)}`);
}
function ok(value, what) { if (!value) throw new Error(what); }
const near = (a, b, tolerance = 1e-3) => a.length === b.length && a.every((v, i) => Math.abs(v - b[i]) <= tolerance);
const type = (name, value) => page(`const i = form.elements["${name}"]; i.value = "${value}"; form.oninput();`);
const boxes = (...names) => page(`return ${JSON.stringify(names)}.map(n => Number(form.elements[n].value))`);
const area = () => boxes("draw_offset_x", "draw_offset_y", "draw_width", "draw_height");
const SETUP_READY = "picture && saved";
// Screen position of a board point on the Robot setup picture.
const screen = (x, y) => page(`const [wx, wy] = picture.view.board.robot.whiteboard;
  const p = new DOMPoint(${x} + wx, ${y} + wy).matrixTransform(picture.g.getScreenCTM()); return [p.x, p.y];`);
async function drag(from, to, modifiers = 0) {
  const a = await screen(...from), b = await screen(...to);
  await mouse("mousePressed", ...a, modifiers);
  await mouse("mouseMoved", (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, modifiers);
  await mouse("mouseMoved", ...b, modifiers);
  await mouse("mouseReleased", ...b, modifiers);
}
const saveTrajectory = (sample = "box.dxf", name = "") => page(`const f = new FormData(); f.append("sample", "${sample}");
  const d = await api("POST", "/api/drawings", f);
  return (await api("POST", "/api/trajectories", { drawing: d.drawing, mode: "auto", name: "${name}" })).id;`);
// Leaves the simulated robot stopped, at home and with no saved setup changes.
const settle = () => page(`await api("POST", "/api/run/stop");
  while (ACTIVE.has((await api("GET", "/api/run")).state)) await new Promise(r => setTimeout(r, 50));
  await api("POST", "/api/run/mark-home");
  await api("PUT", "/api/setup", (await api("GET", "/api/setup/defaults")).setup);`);
const usePort = async () => { await wait(`$("port").options.length`); equal(await page(`return $("port").value`), "simulated", "port"); };

const tests = [];
const test = (name, run) => tests.push([name, run]);

// ---------------------------------------------------------------- all pages
test("every page loads with the menu and no arrows in number boxes", async () => {
  await saveTrajectory();   // Live asks for one when there are none
  for (const [path, name] of [["/setup", "Robot setup"], ["/firmware", "Upload firmware"], ["/gearbox", "Gearbox test"], ["/zero", "Set zero"],
    ["/generator", "1 · Trajectory generator"], ["/preview", "2 · Robot preview"], ["/live", "3 · Live"]]) {
    await open(path);
    equal(await page(`return [...document.querySelectorAll("#nav a")].map(a => a.getAttribute("href"))`),
      ["/setup", "/firmware", "/gearbox", "/zero", "/generator", "/preview", "/live"], path);
    equal(await page(`return [...document.querySelectorAll("#nav [aria-current]")].map(a => a.textContent)`), [name], path);
    ok(await page(`return [...document.querySelectorAll("input[type=number]")].every(i => getComputedStyle(i).appearance === "textfield")`), `${path} has arrows`);
    ok(!await page(`return [...document.querySelectorAll("aside .error")].some(e => !e.hidden)`), `${path} shows an error`);
  }
});
test("an outdated app says so", async () => {
  const { identifier } = await send("Page.addScriptToEvaluateOnNewDocument", { source: `const realFetch = window.fetch;
    window.fetch = (url, ...rest) => url === "/api/outdated" ? Promise.resolve(new Response("{}", { status: 404 })) : realFetch(url, ...rest);` });
  try {
    await open("/gearbox");
    await wait(`document.querySelector("aside .error")?.textContent.includes("was updated")`);
  } finally { await send("Page.removeScriptToEvaluateOnNewDocument", { identifier }); }
});
test("numbers, times and entity counts read well", async () => {
  await open("/setup", SETUP_READY);
  equal(await page(`return [fmtNum(-0.00001), fmtNum(1.23456), fmtDuration(59400), fmtDuration(125000),
    entitySummary({ lines: 1, arcs: 2 }), entitySummary({}), travelLength([0, 0], [[[3, 4], [3, 5]], [[3, 7], [9, 9]]])]`),
    ["0.000", "1.235", "59 s", "2 min 5 s", "1 line, 2 arcs", "—", 7]);
});

// ---------------------------------------------------------------- Robot setup
test("setup: calculated values follow the boxes, and Save keeps them", async () => {
  await open("/setup", SETUP_READY);
  equal([await page(`return $("idlerDistance").value`), await page(`return $("save").textContent`)], ["38.000 in", "Saved"]);
  await type("board_width", 40);
  await wait(`$("idlerDistance").value === "42.000 in" && !$("save").disabled`);
  await page(`$("save").click()`);
  await wait(`$("save").textContent === "Saved"`);
  await open("/setup", SETUP_READY);
  equal(await boxes("board_width"), [40]);
  await page(`$("defaults").click()`);
  await wait(`form.elements.board_width.value === "36" && !$("save").disabled`);
});
test("setup: bad values are explained and can't be saved", async () => {
  await open("/setup", SETUP_READY);
  for (const [name, value, message] of [["board_width", "", "needs a number"], ["board_width", "abc", "needs a number"],
    ["draw_width", 35, "edge of the whiteboard"], ["drawing_speed", 100, "too fast"], ["idler_offset_y", 20.8, "red corners"]]) {
    const before = await page(`return form.elements["${name}"].value`);
    await type(name, value);
    await wait(`$("error").textContent.includes("${message}")`);
    ok(await page(`return $("save").disabled`), `${name}=${value} can be saved`);
    await type(name, before);
    await wait(`$("error").hidden`);
  }
});
test("setup: Full uses the whole whiteboard", async () => {
  await open("/setup", SETUP_READY);
  await page(`$("full").click()`);
  equal(await area(), [0, 0, 36, 24]);
  await wait(`picture.view.board.width === 36 && $("error").hidden`);
});
test("setup: Mount puts the robot at the default spot from the top-left corner", async () => {
  await open("/setup", SETUP_READY);
  await type("board_width", 48);
  await type("board_height", 30.5);
  await type("idler_offset_x", -3);
  await page(`$("mount").click()`);
  await wait(`form.elements.idler_offset_y.value === "31.5" && $("idlerDistance").value === "50.000 in" && $("error").hidden`);
  equal(await boxes("idler_offset_x", "idler_offset_y", "board_width", "board_height"), [-1, 31.5, 48, 30.5]);
});
test("setup: dragging sets the drawable area, inside the board", async () => {
  await open("/setup", SETUP_READY);
  await drag([5, 4], [20, 16]);
  ok(near(await area(), [5, 4, 15, 12], 0.06), `area ${await area()}`);
  await wait(`Math.abs(picture.view.board.width - 15) < 0.06`);
  await drag([20, 10], [40, -5]);
  ok(near(await area(), [20, 0, 16, 10], 0.06), `past the edge: ${await area()}`);
});
test("setup: Shift keeps the drag centred, and a click changes nothing", async () => {
  await open("/setup", SETUP_READY);
  const before = await area(), [x, y] = await screen(10, 10);
  await mouse("mousePressed", x, y);
  await mouse("mouseReleased", x, y);
  equal(await area(), before);
  await drag([12, 5], [30, 15], 8);
  ok(near(await area(), [6, 5, 24, 10], 0.06), `area ${await area()}`);
});
test("setup: the marker follows the mouse and the table shows where it is", async () => {
  await open("/setup", SETUP_READY);
  await send("Input.dispatchMouseEvent", { type: "mouseMoved", x: (await screen(10, 8))[0], y: (await screen(10, 8))[1] });
  await wait(`$("spaces").querySelector(".pointer").textContent !== "—"`);
  const rows = await page(`return [...$("spaces").querySelectorAll(".pointer")].map(c => c.textContent.match(/-?[\\d.]+/g).map(Number))`);
  ok(near(rows[0], [10, 8], 0.06) && near(rows[1], [7, 5], 0.06) && near(rows[2], [11, -17], 0.06), JSON.stringify(rows));
  ok(near(await page(`return ["cx", "cy"].map(a => Number(picture.marker.getAttribute(a)))`), [7, 5], 0.06), "marker");
});
test("setup: the page's string math matches the robot's", async () => {
  await open("/setup", SETUP_READY);
  const id = await saveTrajectory("heart.dxf");
  const worst = await page(`const p = await api("POST", "/api/trajectories/${id}/plan", { points: 200 });
    return Math.max(...p.path.map(([x, y], i) => Math.max(...poseAt(p.board.robot, x, y).map((v, k) => Math.abs(v - p.poses[i][k])))));`);
  ok(worst < 0.002, `strings differ by ${worst} in`);
  equal(await page(`const rg = picture.view.board.robot; return [poseAt(rg, 10, 30), poseAt(rg, -20, 5)]`), [null, null], "out of reach");
});

// ---------------------------------------------------------------- Trajectory generator
const loadSample = async (name) => {
  await open("/generator", `$("sample").options.length > 1`);
  await page(`$("sample").value = "${name}"; $("sample").onchange(); $("load").click();`);
  await wait(`!app.busy && app.drawing && $("stage").querySelector("svg")`);
};
// Clicks a piece near its middle, as a mouse would.
const clickPiece = (id) => page(`const pts = app.pieces.get(${id}), p = pts[Math.floor(pts.length / 2)];
  const s = new DOMPoint(...p).matrixTransform(editor.g.getScreenCTM());
  const hit = document.elementsFromPoint(s.x, s.y).find(e => e.dataset.id === "${id}");
  if (!hit) throw new Error("piece ${id} can't be clicked");
  hit.dispatchEvent(new MouseEvent("click", { bubbles: true, clientX: s.x, clientY: s.y }));`);
const progress = (value) => wait(`$("progress").textContent === "${value} placed"`);
const key = (k, extra = "") => page(`document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "${k}", bubbles: true, ${extra} }))`);

test("generator: automatic order is drawn and saved", async () => {
  await loadSample("box.dxf");
  ok((await page(`return $("stats").innerText`)).includes("4 lines"), "stats");
  await page(`$("saveName").value = "My box"; $("save").click();`);
  await wait(`!$("saved").hidden`);
  ok((await text("saved")).includes("“My box” (4 pieces)"), await text("saved"));
  const link = await page(`return $("saved").querySelector("a").getAttribute("href")`);
  await open(link, `$("stats").innerText.includes("My box")`);
});
test("generator: manual order can place, cut, flip, undo, finish and reset", async () => {
  await loadSample("box.dxf");
  await page(`$("tabs").querySelector("[data-mode=manual]").click()`);
  await progress("0 / 4");
  ok(await page(`return $("save").disabled`), "an unfinished order can be saved");
  await clickPiece(0);
  await progress("1 / 4");
  await key("c");
  equal(await page(`return app.tool`), "cut");
  await clickPiece(1);
  await progress("1 / 5");
  const direction = await page(`return app.manual.placed[0][1]`);
  await key("f");
  await page(`$("stage").querySelector(".hit.placed").dispatchEvent(new MouseEvent("click", { bubbles: true }))`);
  await wait(`app.manual.placed[0][1] === ${!direction}`);
  await key("z", "ctrlKey: true");
  await wait(`app.manual.placed[0][1] === ${direction} && !app.busy`);
  await page(`$("autofinish").click()`);
  await progress("5 / 5");
  await wait(`!$("save").disabled`);
  await page(`$("save").click()`);
  await wait(`$("saved").textContent.includes("box (manual)")`);
  await page(`$("reset").click()`);
  await progress("0 / 4");
});
test("generator: the automatic order can be edited by hand", async () => {
  await loadSample("box.dxf");
  await page(`$("editAuto").click()`);
  await progress("4 / 4");
  equal(await page(`return [app.mode, app.tool]`), ["manual", "flip"]);
});
test("generator: a file can be dropped, and a broken one is explained", async () => {
  await open("/generator", `$("sample").options.length > 1`);
  ok(await page(`return $("load").disabled`), "Load is on with nothing chosen");
  await page(`const data = new DataTransfer(); data.items.add(new File(["garbage"], "broken.dxf"));
    $("drop").dispatchEvent(new DragEvent("drop", { dataTransfer: data, bubbles: true, cancelable: true }));`);
  equal(await text("dropName"), "broken.dxf");
  await page(`$("load").click()`);
  await wait(`$("error").textContent.includes("Not a readable DXF") && $("load").textContent === "Load drawing"`);
});

// ---------------------------------------------------------------- Robot preview
const openPreview = async (sample = "box.dxf", name = "Preview me") => {
  await open("/setup", SETUP_READY);
  const id = await saveTrajectory(sample, name);
  await open(`/preview?t=${id}`, `result?.trajectory.id === "${id}"`);
  return id;
};
test("preview: playback, slider and Show robot", async () => {
  await openPreview();
  const end = await page(`return [play.duration, result.path[result.path.length - 1]]`);
  await page(`$("scrub").value = $("scrub").max; $("scrub").oninput();`);
  ok(near(await page(`return ["cx", "cy"].map(a => Number(anim.pen.getAttribute(a)))`), end[1], 0.02), "pen at the end");
  await page(`$("speed").value = "100"; $("play").click();`);           // starts again from the beginning
  await wait(`anim.t > 0 && anim.t < play.duration || !anim.playing`);
  await wait(`!anim.playing && anim.t === play.duration`);
  equal(await text("play"), "Play");
  await page(`$("showRobot").click()`);
  ok(await page(`return $("stage").querySelector("svg").classList.contains("no-robot")`), "robot still shown");
});
test("preview: the point count changes the plan and the download", async () => {
  await openPreview("box.dxf", "A b/c");
  await page(`$("points").value = 25; $("points").onchange();`);
  await wait(`result.path.length === 25`);
  const file = await page(`let blob, name; const make = URL.createObjectURL, click = HTMLAnchorElement.prototype.click;
    URL.createObjectURL = (b) => { blob = b; return make(b); };
    HTMLAnchorElement.prototype.click = function () { name = this.download; };
    try { $("download").click(); } finally { URL.createObjectURL = make; HTMLAnchorElement.prototype.click = click; }
    return [name, await blob.text()];`);
  equal(file[0], "A_b_c_25.txt");
  const lines = file[1].trimEnd().split("\n");
  equal([lines.length, lines[0], lines[1].split("\t").length], [26, "x\ty\ttheta1\ttheta2\tsteps1\tsteps2\tinterval", 7]);
  await page(`$("points").value = 1; $("points").onchange();`);
  await wait(`$("error").textContent.includes("at least 2")`);
});
test("preview: points can be imported and a trajectory deleted", async () => {
  await openPreview();
  const add = (name, body) => page(`const data = new DataTransfer(); data.items.add(new File([${JSON.stringify(body)}], "${name}"));
    $("importFile").files = data.files; await $("importFile").onchange();`);
  await add("square.csv", "x,y\n0,0\n10,0\n10,5\n\n2,2\n4,3\n");
  await wait(`result.trajectory.name === "square (imported)" && result.pieces.length === 2`);
  await add("empty.txt", "nothing");
  await wait(`$("error").textContent.includes("No points found")`);
  const id = await page(`return $("trajectory").value`);
  await page(`window.confirm = () => false; await $("deleteTraj").onclick();`);
  ok(await page(`return (await api("GET", "/api/trajectories")).some(t => t.id === "${id}")`), "deleted without a yes");
  await page(`window.confirm = () => true; await $("deleteTraj").onclick();`);
  ok(!await page(`return (await api("GET", "/api/trajectories")).some(t => t.id === "${id}")`), "not deleted");
});

// ---------------------------------------------------------------- Live, Set zero, Gearbox test
test("live: draw, pause, resume, stop and return home", async () => {
  await open("/setup", SETUP_READY);
  const id = await saveTrajectory("box.dxf", "Live box");
  await open(`/live?t=${id}&points=40`, `picture && !$("runStart").disabled`);
  await usePort();
  ok((await text("where")).includes("assumed at home"), await text("where"));
  await page(`$("runStart").click()`);
  await wait(`run?.state === "running" && run.index > 0 && !run.at_home && $("where").textContent.includes("last confirmed")`, 15000);
  ok(await page(`return $("runStart").hidden && $("trajectory").disabled`), "controls during a run");
  await page(`$("runPause").click()`);
  await wait(`$("runPause").textContent === "Resume"`);
  await page(`$("runPause").click()`);
  await wait(`run.state === "running"`);
  await page(`$("runStop").click()`);
  await wait(`run.state === "stopped" && !$("homeBox").hidden && $("runStart").disabled`, 15000);
  await page(`$("runHome").click()`);
  await wait(`run.at_home && $("homeBox").hidden && !$("runStart").disabled && $("runState").textContent === "At home"`, 15000);
  ok(near(await page(`return ["cx", "cy"].map(a => Number(picture.marker.getAttribute(a)))`), [0, 0]), "marker at home");
});
test("zero: jog, then set zero", async () => {
  await open("/zero", `!$("setZero").disabled && !document.querySelector(".jog button").disabled`);
  await usePort();
  equal(await page(`return $("zero").value`), "(3.000, 3.000) in");
  await page(`$("distance").value = "0.1"; document.querySelector('[aria-label="Right"]').click();`);
  await wait(`$("state").textContent.startsWith("Zero isn't set")`);
  const [x, y] = await page(`return (await api("GET", "/api/run/position")).pose`);
  ok(near([x, y], [0.1, 0], 0.01), `jogged to ${x}, ${y}`);
  await page(`$("setZero").click()`);
  await wait(`$("state").textContent.startsWith("Zero is set")`);
  ok(await page(`return (await api("GET", "/api/run")).at_home`), "not at home");
});
test("gearbox: both motors run and stop, and too fast is explained", async () => {
  await open("/gearbox", `$("fromSetup").textContent && !$("start").disabled`);
  await usePort();
  ok((await text("fromSetup")).includes("1/16 microstepping, spool ratio 3.500"), await text("fromSetup"));
  equal(await page(`return [...$("motors").options].map(o => o.value)`), ["1", "2", "both"]);
  await page(`$("motors").value = "both"; $("rpm").value = 500; $("start").click();`);
  await wait(`$("error").textContent.includes("Too fast")`);
  await page(`$("rpm").value = 20; $("start").click();`);
  await wait(`$("state").textContent === "Forward · cycle 1 of 5"`);
  ok(await page(`return $("start").hidden && $("motors").disabled && $("error").hidden`), "controls during a test");
  await page(`$("stop").click()`);
  await wait(`$("state").textContent === "Stopped" && !$("start").hidden`);
});

// The app under test has a stand-in arduino-cli: see test_pages.py.
test("firmware: builds, uploads and explains a failure", async () => {
  await open("/firmware", `!$("upload").disabled`);
  await usePort();
  equal(await text("upload"), "Build only (no board chosen)");
  await page(`$("upload").click()`);
  await wait(`$("state").textContent.startsWith("The firmware builds.")`);
  await page(`$("port").add(new Option("Uno", "/dev/ttyGOOD")); $("port").add(new Option("Uno", "/dev/ttyBAD"));
    $("port").value = "/dev/ttyGOOD"; $("port").onchange();`);
  equal(await text("upload"), "Upload");
  await page(`$("upload").click()`);
  await wait(`$("state").textContent.startsWith("Uploading") && $("upload").disabled`);
  await wait(`$("state").textContent === "Uploaded. Set zero before drawing." && $("error").hidden`);
  await page(`$("port").value = "/dev/ttyBAD"; $("board").value = "mega"; $("upload").click();`);
  await wait(`$("state").textContent === "The firmware wasn't uploaded" && $("error").textContent.includes("didn't answer")`);
});

// ---------------------------------------------------------------- run
const results = {};
for (const [name, run] of tests) {
  pageErrors = [];
  try {
    await open("/setup");
    await settle();
    await run();
    results[name] = pageErrors.length ? `script error: ${pageErrors.join("; ")}` : "ok";
  } catch (e) { results[name] = `${e.message}${pageErrors.length ? ` (script error: ${pageErrors.join("; ")})` : ""}`; }
}
process.stdout.write(JSON.stringify(results) + "\n", () => process.exit());
