// Slide navigation and per-slide initialisation (lazy, on first display).
import { D2R, HeadShellModel, matMul, poseMatrix, relativeQ, rotZ, transformPoints } from "./geom.js";
import { RobotView, THREE, clearanceColor, hullGeometry, m4 } from "./view3d.js";
import { barChart, divergingColor, fr, heatmap, lineChart, scatter, svg } from "./charts.js";
import * as PLAN from "./plan-data.js";

const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const HIT = "#c96a45", NOHIT = "#6ea37c", PURPLE = "#b49ad8", SAGE = "#6ea37c", AMBER = "#d9a441", WHITE = "#ffffff";
const isHit = (label) => label !== "no hit";
const LABEL_EN = { "HEAVY hit": "heavy hit", hit: "hit", "slight hit": "slight hit", "no hit": "no hit" };
const pct = (x, n = 1) => `${fr(100 * x, n)} %`;

// ------------------------------------------------------------------ data
const files = ["geometry", "runs", "validation", "cone", "slices", "segment", "filter", "meta", "bench", "strategies", "table_slice", "library_study", "library", "checker"];
const D = {};
await Promise.all(files.map(async (f) => { D[f] = await (await fetch(`assets/data/${f}.json`)).json(); }));
const model = new HeadShellModel(D.geometry);
const ctx = { geo: D.geometry, model };
const MOVES = Object.keys(D.runs);
const ST = D.strategies.res;

// ------------------------------------------------------------------ navigation
const slides = $$(".slide");
let cur = -1;
const inited = new Set();
const INIT = {};
function fit() {
  const s = Math.min(window.innerWidth / 1280, window.innerHeight / 720);
  window.__stageScale = s;
  $("#stage").style.transform = `translate(${-640 * s}px, ${-360 * s}px) scale(${s})`;
}
window.addEventListener("resize", fit);
fit();
function show(i) {
  i = Math.max(0, Math.min(slides.length - 1, i));
  if (i === cur) return;
  slides.forEach((s, k) => s.classList.toggle("active", k === i));
  cur = i;
  $("#counter").textContent = `${i + 1} / ${slides.length}`;
  history.replaceState(null, "", `#${i + 1}`);
  const key = slides[i].dataset.title;
  if (!inited.has(i) && INIT[key]) {
    inited.add(i);
    try { INIT[key](slides[i]); } catch (e) { console.error(`init "${key}"`, e); }
  }
  window.dispatchEvent(new CustomEvent("slidechange", { detail: i }));
}
window.addEventListener("keydown", (e) => {
  const tag = e.target && e.target.tagName;
  if (tag === "SELECT") return;
  const range = e.target && e.target.type === "range";
  if (["ArrowRight", "PageDown", " "].includes(e.key) && !(range && e.key === "ArrowRight")) { e.preventDefault(); show(cur + 1); }
  else if (["ArrowLeft", "PageUp"].includes(e.key) && !(range && e.key === "ArrowLeft")) { e.preventDefault(); show(cur - 1); }
  else if (e.key === "Home") show(0);
  else if (e.key === "End") show(slides.length - 1);
});
document.addEventListener("change", (e) => { if (e.target.type === "range" || e.target.tagName === "SELECT") e.target.blur(); });
$("#prev").onclick = () => show(cur - 1);
$("#next").onclick = () => show(cur + 1);
window.__show = show;

// ------------------------------------------------------------------ helpers
function onSlideVisible(slideEl, fn) {
  window.addEventListener("slidechange", (e) => { if (slides[e.detail] === slideEl) fn(); });
}
function isActive(slideEl) { return slides[cur] === slideEl; }
function radio(container, attr, fn) {
  const btns = $$(`[data-${attr}]`, container);
  btns.forEach((b) => (b.onclick = () => { btns.forEach((x) => x.classList.toggle("on", x === b)); fn(b.dataset[attr]); }));
}
function worstQ(n) { const r = D.runs[n]; return r.Q[r.worst]; }
function fmtQ(q) { return `x ${fr(q[0], 0)} y ${fr(q[1], 0)} z ${fr(q[2], 0)} mm · roll ${fr(q[3], 0)}° pitch ${fr(q[4], 0)}° yaw ${fr(q[5], 0)}°`; }
function button(parent, label, cls, onclick, data) {
  const b = document.createElement("button");
  b.textContent = label;
  if (cls) b.className = cls;
  if (data) Object.assign(b.dataset, data);
  if (onclick) b.onclick = onclick;
  parent.appendChild(b);
  return b;
}
// frame player driven by a timer, stops when its slide is left
function player(slideEl, { range, playBtn, n, onFrame, fps = 15 }) {
  range.max = n - 1;
  let timer = null;
  const stop = () => { clearInterval(timer); timer = null; playBtn.textContent = "▶"; };
  playBtn.onclick = () => {
    if (timer) return stop();
    playBtn.textContent = "❚❚";
    if (+range.value >= n - 1) range.value = 0;
    timer = setInterval(() => {
      if (+range.value >= +range.max) return stop();
      range.value = +range.value + 1;
      onFrame(+range.value);
    }, 1000 / fps);
  };
  range.oninput = () => onFrame(+range.value);
  window.addEventListener("slidechange", (e) => { if (slides[e.detail] !== slideEl) stop(); });
  return { stop, set(nn, f) { stop(); n = nn; range.max = nn - 1; range.value = 0; if (f) fps = f; } };
}
function verdict(id, text, kept = false) { const e = $(id); e.innerHTML = (kept ? "Kept. " : "Ruled out. ") + text; }
function impact(id, key) {
  const r = ST[key];
  const w = Math.max(2, Math.round(160 * r.flag_share));
  $(id).innerHTML = `<span class="bar" style="width:${w}px"></span>Flags ${pct(r.flag_share)} of the library's frames at 5 mm (the mesh itself flags ${pct(ST.mesh.flag_share)}). False-unsafe: ${pct(r.false_unsafe, r.false_unsafe < 0.01 ? 2 : 1)}.` +
    (r.missed_lib > 0.0005 ? ` Does not find ${pct(r.missed_lib)} of the frames that the mesh puts below 5 mm.` : "") + ` Labels: ${r.labels_ok}/13.`;
}

// ------------------------------------------------------------------ labels
const README_LABELS = [ // README.md, "Real-world labels"
  ["dying1", "HEAVY hit", -6.8, -9.6, true, true], ["dance2", "hit", -1.7, -3.7, true, true], ["dance3", "hit", -1.1, -4.1, true, true],
  ["side_peekaboo", "slight hit", -0.2, -2.9, true, true], ["fear1", "hit", 3.5, 2.0, false, true], ["lonely1", "hit", 0.7, 0.0, true, true],
  ["curious1", "no hit", 12.7, 3.3, false, false], ["amazed1", "no hit", 15.8, 15.9, false, false], ["downcast1", "no hit", 7.5, 1.4, false, false],
  ["welcoming2", "no hit", 9.9, 8.2, false, false], ["relief1", "no hit", 7.4, 10.0, false, false], ["waiting", "no hit", -4.8, -1.3, true, true],
  ["proud3", "no hit", 8.0, 6.0, false, false],
];
INIT["The 13 labelled runs"] = (el) => {
  const v = (flag, hit) => {
    const ok = flag === hit;
    return `<span class="tag ${ok ? "ok" : "bad"}">${flag ? "flagged" : "not flagged"} ${ok ? "✔" : "✘"}</span>${ok ? "" : hit ? " <span class='tiny'>false-safe</span>" : " <span class='tiny'>false-unsafe</span>"}`;
  };
  $("#labels-table tbody", el).innerHTML = README_LABELS.map(([n, lab, m, p, f3, f5]) => `<tr><td class="mono">${n}</td><td><span class="tag ${isHit(lab) ? "hit" : "nohit"}">${LABEL_EN[lab]}</span></td>
    <td class="num">${fr(m)}</td><td class="num">${fr(p)}</td><td>${v(f3, isHit(lab))}</td><td>${v(f5, isHit(lab))}</td></tr>`).join("") +
    `<tr><td colspan="4">correct</td><td><b>11/13</b></td><td><b>12/13</b> <span class="tiny">(Placo shapes: 10/13)</span></td></tr>`;
  const bars = MOVES.map((n) => ({ label: n, value: D.runs[n].worst_mm, color: isHit(D.runs[n].label) ? HIT : NOHIT })).sort((a, b) => a.value - b.value);
  barChart($("#labels-bars", el), { bars, w: 540, h: 330, ylabel: "smallest measured gap [mm]", hlines: [{ y: 5, label: "5 mm", color: AMBER }, { y: 3, label: "3 mm", color: "#8a7440" }] });
};

// ------------------------------------------------------------------ axes on the real robot
const AXES = {
  x: { amp: 15, text: "x moves the head forward (+) and back (−), in mm. When the head moves back, it has more space to pitch down." },
  y: { amp: 15, text: "y moves the head toward the robot's left (+) or right (−)." },
  z: { amp: 15, off: -5, text: "z moves the head up (+) or down (−). The shell rim is below the head, so a negative z moves the two nearer." },
  roll: { amp: 20, text: "roll turns the head about the forward axis. A positive roll tilts it toward the robot's right." },
  pitch: { amp: 20, text: "pitch turns the head about the left axis. A positive pitch tilts it down, toward the front of the rim." },
  yaw: { amp: 40, text: "yaw turns the head about the vertical axis. A positive yaw turns the head to the left." },
  body_yaw: { amp: 45, text: "body_yaw turns the body and the shell under the head. The head pose stays in world coordinates. Thus a body turn changes the head yaw relative to the shell." },
};
INIT["Head axes"] = (el) => {
  const view = new RobotView($("#axes-view", el), ctx, { full: true, collision: false, clearance: false, witness: false, camera: [520, -470, 330], targetZ: 120 });
  const deco = new THREE.Group();
  view.scene.add(deco);
  const mat = new THREE.MeshBasicMaterial({ color: 0xc96a45, depthTest: false, transparent: true });
  function arrow(dir, origin, len) {
    const g = new THREE.Group();
    for (const s of [1, -1]) {
      const a = new THREE.ArrowHelper(dir.clone().multiplyScalar(s), origin, len, 0xc96a45, 14, 9);
      a.line.material.depthTest = false; a.cone.material.depthTest = false;
      a.renderOrder = 20;
      g.add(a);
    }
    return g;
  }
  function arc(axis, center, radius) {
    const g = new THREE.Group();
    const tor = new THREE.Mesh(new THREE.TorusGeometry(radius, 1.6, 8, 64, Math.PI * 1.5), mat);
    const head = new THREE.Mesh(new THREE.ConeGeometry(5, 13, 16), mat);
    head.position.set(radius, 0, 0);
    head.rotation.z = 0; // cone points +y, which is the tangent at angle 0
    head.position.set(Math.cos(Math.PI * 1.5) * radius, Math.sin(Math.PI * 1.5) * radius, 0);
    head.rotation.z = Math.PI * 1.5;
    g.add(tor, head);
    g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
    g.position.copy(center);
    g.renderOrder = 20;
    tor.renderOrder = head.renderOrder = 20;
    return g;
  }
  let axis = "pitch", t0 = performance.now(), raf = 0;
  const btns = $("#axes-btns", el);
  for (const k of Object.keys(AXES)) button(btns, k, k === axis ? "on" : "", null, { axis: k });
  radio(btns, "axis", (k) => { axis = k; t0 = performance.now(); $("#axes-text", el).textContent = AXES[k].text; });
  $("#axes-text", el).textContent = AXES[axis].text;
  const Z0 = D.geometry.head_z_offset;
  function frame(now) {
    raf = 0;
    if (!isActive(el)) return;
    const s = Math.sin(((now - t0) / 2600) * 2 * Math.PI);
    const A = AXES[axis];
    const qw = [0, 0, 0, 0, 0, 0];
    let by = 0;
    const idx = { x: 0, y: 1, z: 2, roll: 3, pitch: 4, yaw: 5 }[axis];
    if (axis === "body_yaw") by = A.amp * s; else qw[idx] = (A.off || 0) + A.amp * s;
    view.setBodyYaw(by);
    view.setPose(relativeQ(qw, by));
    deco.clear();
    const o = new THREE.Vector3(qw[0], qw[1], qw[2] + Z0);
    const ex = new THREE.Vector3(1, 0, 0), ey = new THREE.Vector3(0, 1, 0), ez = new THREE.Vector3(0, 0, 1);
    if (axis === "x") deco.add(arrow(ex, o, 85));
    if (axis === "y") deco.add(arrow(ey, o, 85));
    if (axis === "z") deco.add(arrow(ez, o, 85));
    if (axis === "roll") deco.add(arc(ex, o.clone().add(new THREE.Vector3(75, 0, 0)), 40));
    if (axis === "pitch") deco.add(arc(ey, o.clone().add(new THREE.Vector3(0, 80, 0)), 40));
    if (axis === "yaw") deco.add(arc(ez, o.clone().add(new THREE.Vector3(0, 0, 70)), 45));
    if (axis === "body_yaw") deco.add(arc(ez, new THREE.Vector3(0, 0, 40), 115));
    const v = axis === "body_yaw" ? by : qw[idx];
    $("#axes-overlay", el).innerHTML = `<b>${axis}</b> = ${fr(v, 1)} ${["x", "y", "z"].includes(axis) ? "mm" : "°"}`;
    view.render();
    raf = requestAnimationFrame(frame);
  }
  onSlideVisible(el, () => { view.resize(); if (!raf) raf = requestAnimationFrame(frame); });
  raf = requestAnimationFrame(frame);
};

INIT["Collision model"] = (el) => {
  const view = new RobotView($("#cm-view", el), ctx, { full: true, camera: [520, -470, 330], targetZ: 120 });
  const TINTS = [0x6ea37c, 0xc96a45, 0xd9a441, 0x7a9cc6, 0xb49ad8, 0x5fb3a8, 0xd77fa1];
  view.pieces.forEach((m, i) => { m.userData.base = TINTS[i]; m.material.color.setHex(TINTS[i]); });
  const MODES = {
    real: { body: 1, head: 1, hull: false, pieces: false, text: "The real parts, from the visual meshes in robot.urdf. The collision check does not use them." },
    collision: { body: 0, head: 0, hull: true, pieces: true, text: "The collision model: one convex hull for the head and 7 convex blocks for the shell rim, each in its own colour. The white line connects the nearest points." },
    both: { body: 0.3, head: 0.3, hull: true, pieces: true, text: "The two together. The convex shapes follow the real parts only approximately: outside them at some points, inside them at others." },
    "head hull": { body: 1, head: 0.3, hull: true, pieces: false, text: "The convex hull of the head, 70 vertices. It goes across the hollows of the head, but the 1.15.1 head comes out of it by up to 7 mm at some points." },
    "7 shell pieces": { body: 0.25, head: 1, hull: false, pieces: true, text: "The shell rim in 7 convex blocks. The spaces between them are part of the model: there is no check there." },
  };
  let mode = "both";
  const r = view.setPose([0, 0, 0, 0, 0, 0]);
  $("#cm-overlay", el).innerHTML = `<b>neutral pose</b> · gap ${fr(r.d, 1)} mm, nearest piece ${D.geometry.shell[r.piece].name}`;
  $("#cm-sleep", el).textContent = fr(model.clearance(D.meta.sleep_q).d, 1);
  const mats = (groups) => { const s = new Set(); groups.forEach((g) => g.traverse((o) => { if (o.isMesh) s.add(o); })); return [...s]; };
  const setOpacity = (meshes, op) => meshes.forEach((o) => {
    if (!o.userData.ownMat) { o.material = o.material.clone(); o.userData.ownMat = true; }
    o.material.transparent = op < 1; o.material.opacity = op; o.material.depthWrite = op > 0.6; o.visible = op > 0.01; o.material.needsUpdate = true;
  });
  const apply = () => {
    const M = MODES[mode];
    setOpacity(mats([view.world, view.visualBody]), M.body);
    setOpacity(mats([view.head.visual]), M.head);
    view.head.hull.visible = M.hull;
    view.head.mat.opacity = M.pieces ? 0.55 : 0.75;
    view.pieces.forEach((p) => { p.visible = M.pieces; p.material.opacity = 0.92; });
    view.witness.visible = M.hull && M.pieces;
    $("#cm-text", el).textContent = M.text;
    view.render();
  };
  const btns = $("#cm-btns", el);
  for (const k of Object.keys(MODES)) button(btns, k, k === mode ? "on" : "", null, { cm: k });
  radio(btns, "cm", (k) => { mode = k; apply(); });
  apply();
  view.visualsReady.then(apply);
  onSlideVisible(el, () => { view.resize(); apply(); });
};

// ------------------------------------------------------------------ drivers
INIT["What drives contact"] = (el) => {
  const mk = (id) => new RobotView($(id, el), ctx, { visual: false, camera: [330, -470, 300], targetZ: 160 });
  const views = [mk("#dc-a"), mk("#dc-b")];
  views[0].controls.addEventListener("change", () => { views[1].camera.position.copy(views[0].camera.position); views[1].controls.target.copy(views[0].controls.target); views[1].controls.update(); });
  const arrows = views.map((v) => { const a = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 32, 0xffffff, 9, 6); a.line.material.depthTest = false; a.cone.material.depthTest = false; a.renderOrder = 30; v.body.add(a); return a; });
  const deg = (v) => `${fr(v, 0)}°`, mm = (v) => `${fr(v, 0)} mm`;
  const desc = (q) => `roll ${deg(q[3])}, pitch ${deg(q[4])}, yaw ${deg(q[5])} · x ${mm(q[0])}, y ${mm(q[1])}, z ${mm(q[2])}`;
  const show = (i, q, title, label) => {
    const v = views[i], r = v.setPose(q);
    const pA = new THREE.Vector3(...r.pA), pB = new THREE.Vector3(...r.pB);
    let n = r.d >= 0 ? pA.clone().sub(pB) : new THREE.Vector3(...r.n).multiplyScalar(-1);
    if (n.length() < 1e-6) n = new THREE.Vector3(0, 0, 1);
    arrows[i].position.copy(pB);
    arrows[i].setDirection(n.normalize());
    v.render();
    const id = i ? "b" : "a";
    $(`#dc-${id}-o`, el).innerHTML = `<b>${title}</b> · ${label}`;
    const col = r.d < 0 ? HIT : r.d < 5 ? AMBER : SAGE;
    $(`#dc-${id}-c`, el).innerHTML = `<span style="font-size:22px;font-weight:800;color:${col}">${fr(r.d, 1)} mm</span> &nbsp;${desc(q)}`;
  };
  const PAIRS = {
    pos: () => { show(0, worstQ("amazed1"), "amazed1", "no hit"); show(1, worstQ("dance2"), "dance2", "hit"); return ["amazed1", "dance2"]; },
    yaw: () => { const q = worstQ("fear1"); show(0, q, "fear1", `hit, real yaw ${deg(q[5])}`); show(1, [...q.slice(0, 5), 0], "fear1", "same pose, yaw 0"); return ["fear1"]; },
  };
  let ringed = [];
  const draw = () => {
    const pts = MOVES.map((n) => { const q = worstQ(n); return { n, x: q[3], y: q[4], hit: isHit(D.runs[n].label) }; });
    const box = $("#drivers-scatter", el);
    box.innerHTML = "";
    const W = 520, H = 400, pl = 40, pr = 150, pt = 16, pb = 34, x0 = -35, x1 = 35, y0 = -30, y1 = 40;
    const s = svg("svg", { width: W, height: H }, box);
    const X = (v) => pl + ((v - x0) / (x1 - x0)) * (W - pl - pr), Y = (v) => pt + (1 - (v - y0) / (y1 - y0)) * (H - pt - pb);
    for (let t = -30; t <= 30; t += 10) { svg("line", { x1: X(t), x2: X(t), y1: pt, y2: H - pb, stroke: "#1c1c1c" }, s); svg("text", { x: X(t), y: H - pb + 14, "text-anchor": "middle" }, s).textContent = fr(t, 0); }
    for (let t = -30; t <= 40; t += 10) { svg("line", { x1: pl, x2: W - pr, y1: Y(t), y2: Y(t), stroke: "#1c1c1c" }, s); svg("text", { x: pl - 5, y: Y(t) + 3.5, "text-anchor": "end" }, s).textContent = fr(t, 0); }
    svg("line", { x1: X(0), x2: X(0), y1: pt, y2: H - pb, stroke: "#3a3a3a" }, s);
    svg("line", { x1: pl, x2: W - pr, y1: Y(0), y2: Y(0), stroke: "#3a3a3a" }, s);
    svg("text", { x: W - pr, y: H - 3, "text-anchor": "end" }, s).textContent = "roll [°]";
    svg("text", { x: pl, y: 11 }, s).textContent = "pitch [°]";
    // labels in a column to the right, sorted by height, with leader lines
    const order = [...pts].sort((a, b) => b.y - a.y);
    const step = (H - pt - pb) / order.length;
    order.forEach((p, i) => {
      const ly = pt + step * (i + 0.5), lx = W - pr + 26;
      const c = p.hit ? HIT : NOHIT;
      svg("path", { d: `M${X(p.x)},${Y(p.y)}L${W - pr + 6},${ly}L${lx - 4},${ly}`, stroke: c, "stroke-opacity": 0.45, fill: "none" }, s);
      svg("text", { x: lx, y: ly + 4, style: `font-size:11.5px;fill:${ringed.includes(p.n) ? "#fff" : "#c9c9c9"};font-weight:${ringed.includes(p.n) ? 700 : 400}` }, s).textContent = p.n;
    });
    for (const p of pts) {
      const c = p.hit ? HIT : NOHIT;
      if (ringed.includes(p.n)) svg("circle", { cx: X(p.x), cy: Y(p.y), r: 10, fill: "none", stroke: "#fff", "stroke-width": 1.5 }, s);
      svg("circle", { cx: X(p.x), cy: Y(p.y), r: 6, fill: c, stroke: "#000", "stroke-width": 1.2 }, s).appendChild(document.createElementNS("http://www.w3.org/2000/svg", "title")).textContent = `${p.n}: roll ${fr(p.x, 1)}°, pitch ${fr(p.y, 1)}°`;
    }
  };
  const set = (k) => { ringed = PAIRS[k](); draw(); };
  radio($("#dc-pairs", el), "pair", set);
  set("pos");
  onSlideVisible(el, () => views.forEach((v) => v.resize()));
};

// ------------------------------------------------------------------ chain
// ------------------------------------------------------------------ sandbox with player
INIT["Sandbox"] = (el) => {
  const view = new RobotView($("#sandbox-view", el), ctx, { visual: true });
  const dims = [["x", "x [mm]", -30, 30], ["y", "y [mm]", -30, 30], ["z", "z [mm]", -50, 30], ["roll", "roll [°]", -40, 40], ["pitch", "pitch [°]", -40, 40], ["yaw", "yaw [°]", -80, 80], ["by", "body_yaw [°]", -160, 160]];
  const inputs = {};
  for (const [k, lab, lo, hi] of dims) {
    const row = document.createElement("div");
    row.className = "slider";
    row.innerHTML = `<span>${lab}</span><input type="range" min="${lo}" max="${hi}" step="0.1" value="0"><output>0</output>`;
    $("#sb-sliders", el).appendChild(row);
    inputs[k] = { inp: $("input", row), out: $("output", row) };
    inputs[k].inp.addEventListener("input", () => { stopPlay(); update(); });
  }
  const marginIn = $("#sb-margin", el);
  marginIn.addEventListener("input", () => { $("#sb-margin-o", el).textContent = `${fr(+marginIn.value)} mm`; view.margin = +marginIn.value; update(); });
  function update() {
    const v = Object.fromEntries(Object.entries(inputs).map(([k, o]) => [k, +o.inp.value]));
    for (const [k, o] of Object.entries(inputs)) o.out.textContent = fr(v[k], 1);
    const qr = relativeQ([v.x, v.y, v.z, v.roll, v.pitch, v.yaw], v.by);
    view.setBodyYaw(v.by);
    const t0 = performance.now();
    const r = view.setPose(qr);
    const ms = performance.now() - t0;
    const M = view.margin;
    const dEl = $("#sb-d", el);
    dEl.textContent = fr(r.d, 1);
    dEl.style.color = "#" + clearanceColor(r.d, M).getHexString();
    $("#sb-state", el).textContent = r.d < 0 ? "overlap (depth)" : r.d < M ? "in the margin" : "clear";
    const hitP = r.per.map((d, i) => [d, D.geometry.shell[i].name]).filter(([d]) => d < M).map(([d, n]) => `${n} ${fr(d, 1)}`);
    $("#sb-info", el).innerHTML = `nearest piece: ${D.geometry.shell[r.piece].name}<br>${hitP.length ? "in the margin: " + hitP.join(", ") : "no piece in the margin"}<br>relative yaw ${fr(qr[5], 1)}° · ${fr(ms, 1)} ms for 7 pieces`;
    $("#sandbox-overlay", el).innerHTML = `pose relative to the body: ${fmtQ(qr)}`;
    return r;
  }
  const setAll = (q, by = 0) => { ["x", "y", "z", "roll", "pitch", "yaw"].forEach((k, i) => (inputs[k].inp.value = q[i])); inputs.by.inp.value = by; return update(); };
  const pre = $("#sb-presets", el);
  button(pre, "neutral", "", () => { stopPlay(); setAll([0, 0, 0, 0, 0, 0]); });
  button(pre, "SDK sleep", "", () => { stopPlay(); setAll(D.meta.sleep_q); });
  for (const n of MOVES) button(pre, n, isHit(D.runs[n].label) ? "hit" : "nohit", () => { stopPlay(); setAll(worstQ(n)); });
  $("#sb-vis", el).onchange = (e) => view.setVisual(e.target.checked);
  $("#sb-inf", el).onchange = (e) => view.setInflated(e.target.checked);
  $("#sb-wit", el).onchange = (e) => view.setWitness(e.target.checked);

  // move picker
  const sel = $("#sb-move", el);
  const tracks = {};
  const group = (label, items) => {
    const og = document.createElement("optgroup");
    og.label = label;
    for (const [key, name] of items) { const o = document.createElement("option"); o.value = key; o.textContent = name; og.appendChild(o); }
    sel.appendChild(og);
  };
  for (const n of MOVES) {
    const r = D.runs[n];
    tracks[`m:${n}`] = { t: r.t, Q: r.Q, d: r.dm, label: `${n}, measured run (${LABEL_EN[r.label]})` };
    tracks[`t:${n}`] = { t: r.t, Q: r.QT, d: r.dt, label: `${n}, recorded targets (${LABEL_EN[r.label]})` };
  }
  const LIB = D.library;
  for (const [n, m] of Object.entries(LIB)) tracks[`l:${n}`] = { t: m.Q.map((_, i) => i * m.dt), Q: m.Q, d: m.d, label: `${n.replace(/^(emo|dance):/, "")}, ${m.family} as authored` };
  group("recorded runs, measured", MOVES.map((n) => [`m:${n}`, `${n} (measured)`]));
  group("recorded runs, targets", MOVES.map((n) => [`t:${n}`, `${n} (target)`]));
  group("emotions (dataset)", Object.keys(LIB).filter((n) => n.startsWith("emo:")).map((n) => [`l:${n}`, n.slice(4)]));
  group("dances", Object.keys(LIB).filter((n) => n.startsWith("dance:")).map((n) => [`l:${n}`, n.slice(6)]));
  sel.value = "m:lonely1";
  const range = $("#sb-t", el), playBtn = $("#sb-play", el);
  let tr = null, chart = null, playing = false, simT = 0, last = 0, raf = 0;
  function stopPlay() { playing = false; playBtn.textContent = "▶"; }
  function frameAt(k) {
    k = Math.max(0, Math.min(tr.Q.length - 1, k));
    range.value = k;
    const r = setAll(tr.Q[k], 0);
    $("#sb-time", el).textContent = `${fr(tr.t[k] - tr.t[0], 2)} s`;
    chart.cursor(tr.t[k] - tr.t[0]);
    return r;
  }
  function load(key) {
    stopPlay();
    tr = tracks[key];
    range.max = tr.Q.length - 1;
    const tt = tr.t.map((x) => x - tr.t[0]);
    chart = lineChart($("#sb-chart", el), { w: 840, h: 96, pad: [18, 14, 20, 46], xlabel: "t [s]", ylabel: "gap [mm], mesh", series: [{ x: tt, y: tr.d, color: WHITE, width: 1.4 }], hlines: [{ y: 5, color: AMBER, label: "5 mm" }] });
    const k0 = tr.d.indexOf(Math.min(...tr.d));
    frameAt(k0);
  }
  sel.onchange = () => load(sel.value);
  range.oninput = () => { stopPlay(); frameAt(+range.value); };
  function tick(now) {
    raf = 0;
    if (!playing || !isActive(el)) return stopPlay();
    simT += ((now - last) / 1000) * +$("#sb-speed", el).value;
    last = now;
    const t = tr.t[0] + simT;
    let k = +range.value;
    while (k < tr.t.length - 1 && tr.t[k + 1] <= t) k++;
    frameAt(k);
    if (k >= tr.t.length - 1) return stopPlay();
    raf = requestAnimationFrame(tick);
  }
  playBtn.onclick = () => {
    if (playing) return stopPlay();
    if (+range.value >= tr.Q.length - 1) range.value = 0;
    playing = true; playBtn.textContent = "❚❚";
    simT = tr.t[+range.value] - tr.t[0]; last = performance.now();
    raf = requestAnimationFrame(tick);
  };
  window.__sandbox = { play(key) { sel.value = key; load(key); range.value = 0; playBtn.onclick(); }, view, get frame() { return +range.value; } };
  load("m:lonely1");
  onSlideVisible(el, () => view.resize());
  setTimeout(() => {
    let worst = 0, npen = 0;
    for (const r of D.validation) { const c = model.clearance(r.q); worst = Math.max(worst, Math.abs(c.d - r.d)); if (r.d < 0) npen++; }
    $("#sb-check", el).innerHTML = `Check in this browser: ${D.validation.length} poses (${npen} with overlap) compared with coal, largest difference ${worst.toFixed(4)} mm.`;
    window.__distanceCheck = { n: D.validation.length, worst };
  }, 300);
};

// ------------------------------------------------------------------ per-axis limits
const SL = D.slices;
INIT["Strategy: per-axis limits"] = (el) => {
  const L = D.strategies.axis_limits;
  $("#ax-lims", el).textContent = `x ${fr(L.x[0], 0)} to ${fr(L.x[1], 1)} mm, z ≥ ${fr(L.z[0], 1)} mm, roll ${fr(L.roll[0], 1)} to ${fr(L.roll[1], 1)}°, pitch ${fr(L.pitch[0], 1)} to ${fr(L.pitch[1], 1)}°; y and yaw get to the ends of the sweep`;
  $("#ax-base", el).textContent = `x ${fr(SL.base[0])} y ${fr(SL.base[1])} z ${fr(SL.base[2])} mm, yaw ${fr(SL.base[5])}°`;
  heatmap($("#axis-heat", el), {
    xs: SL.roll, ys: SL.pitch, Z: SL.exact, M: 5, w: 520, h: 470, xlabel: "roll [°]", ylabel: "pitch [°]",
    contours: [{ Z: SL.exact, level: 0, color: HIT }, { Z: SL.exact, level: 5, color: AMBER }],
    overlay: (s, X, Y) => {
      svg("rect", { x: X(L.roll[0]), y: Y(L.pitch[1]), width: X(L.roll[1]) - X(L.roll[0]), height: Y(L.pitch[0]) - Y(L.pitch[1]), fill: "none", stroke: SAGE, "stroke-width": 1.8, "stroke-dasharray": "7 4" }, s);
      const P = SL.pts;
      for (const [x, y, c, hollow, lab] of [[P.lonely1.max_roll[3], P.lonely1.max_roll[4], HIT, false, "lonely1 (hit)"], [P.amazed1.max_roll[3], P.amazed1.max_roll[4], NOHIT, true, "amazed1, largest roll"], [P.waiting.max_pitch[3], P.waiting.max_pitch[4], NOHIT, true, "waiting, largest pitch"]]) {
        svg("circle", { cx: X(x), cy: Y(y), r: 5.5, fill: hollow ? "#000" : c, stroke: c, "stroke-width": 2.2 }, s);
        svg("text", { x: X(x) + 8, y: Y(y) + 4, style: "font-size:11.5px;fill:#fff;font-weight:600" }, s).textContent = lab;
      }
    },
  });
  verdict("#v-axis", `With these limits, it does not find ${ST.axis.missed_hits.length} of the 6 recorded hits (${ST.axis.missed_hits.join(", ")}). It flags downcast1 and waiting, which did not touch. ${ST.axis.labels_ok}/13 labels correct.`);
  impact("#i-axis", "axis");
};

// ------------------------------------------------------------------ tilt cone in 3D
// shared cone helpers (θmax table at 5 mm from build_strategies)
const C5 = D.strategies.cone5;
function interpArr(x, xs, ys) {
  if (x <= xs[0]) return ys[0];
  for (let i = 1; i < xs.length; i++) if (x <= xs[i]) { const t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]); return ys[i - 1] + t * (ys[i] - ys[i - 1]); }
  return ys[ys.length - 1];
}
function coneTmAt(phi, z) {
  const zs = C5.z, zi = Math.max(0, Math.min(zs.length - 1, interpArr(-z, zs.map((v) => -v), zs.map((_, i) => i))));
  const i0 = Math.floor(Math.min(zi, zs.length - 2)), f = zi - i0;
  const row = (i) => interpArr(((phi % 360) + 360) % 360, [...C5.phi, 360], [...C5.tm[i], C5.tm[i][0]]);
  return row(i0) * (1 - f) + row(i0 + 1) * f;
}
function drawCone(group, apex, z, L = 150) {
  group.clear();
  const pos = [], rim = [];
  const dirAt = (phi) => { const th = coneTmAt(phi, z) * D2R, p = phi * D2R; return new THREE.Vector3(Math.sin(th) * Math.cos(p), Math.sin(th) * Math.sin(p), Math.cos(th)).multiplyScalar(L).add(apex); };
  for (let phi = 0; phi < 360; phi += 5) { const a = dirAt(phi), b = dirAt(phi + 5); pos.push(apex.x, apex.y, apex.z, a.x, a.y, a.z, b.x, b.y, b.z); }
  for (let phi = 0; phi <= 360; phi += 5) { const a = dirAt(phi); rim.push(a.x, a.y, a.z); }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  const rg = new THREE.BufferGeometry();
  rg.setAttribute("position", new THREE.Float32BufferAttribute(rim, 3));
  const rl = new THREE.Line(rg, new THREE.LineBasicMaterial({ color: 0xffffff, depthTest: false }));
  rl.renderOrder = 25;
  group.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false, depthTest: false })), rl);
}
function headAxisArrow(group, q, apex, color) {
  const T = poseMatrix(q);
  const ar = new THREE.ArrowHelper(new THREE.Vector3(T[2], T[6], T[10]), apex, 175, color, 18, 10);
  ar.line.material.depthTest = false; ar.cone.material.depthTest = false; ar.renderOrder = 30;
  group.add(ar);
}
// pose with tilt θ toward direction φ (body frame), yaw 0
function tiltPoseQ(theta, phi, z) {
  const ax = [-Math.sin(phi * D2R), Math.cos(phi * D2R), 0], t = theta * D2R, c = Math.cos(t), s = Math.sin(t), C = 1 - c;
  const [x, y, zz] = ax;
  const R = [c + x * x * C, x * y * C - zz * s, x * zz * C + y * s, x * y * C + zz * s, c + y * y * C, y * zz * C - x * s, x * zz * C - y * s, y * zz * C + x * s, c + zz * zz * C];
  const T = [R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], z, 0, 0, 0, 1];
  const pitch = -Math.asin(Math.max(-1, Math.min(1, T[8]))), roll = Math.atan2(T[9], T[10]), yaw = Math.atan2(T[4], T[0]);
  return [0, 0, z, roll / D2R, pitch / D2R, yaw / D2R];
}

INIT["Strategy: tilt cone"] = (el) => {
  const view = new RobotView($("#cone-view", el), ctx, { visual: false, headOpacity: 0.25, camera: [460, -520, 360], targetZ: 190 });
  const coneGroup = new THREE.Group();
  view.scene.add(coneGroup);
  const Z0 = D.geometry.head_z_offset;
  const zIn = $("#cone-z", el), playB = $("#cone-play", el);
  let autoZ = true, raf = 0, t0 = performance.now();
  playB.onclick = () => { autoZ = !autoZ; playB.textContent = autoZ ? "❚❚" : "▶"; t0 = performance.now(); };
  zIn.addEventListener("input", () => { autoZ = false; playB.textContent = "▶"; });
  // top views
  const W = 260, H = 222, cx = W / 2, cy = H / 2 + 2;
  const polar = svg("svg", { width: W, height: H }, $("#cone-polar", el));
  const Rp = 86, tmax = 52;
  for (const t of [10, 20, 30, 40]) { svg("circle", { cx, cy, r: (Rp * t) / tmax, fill: "none", stroke: "#222" }, polar); svg("text", { x: cx + 2, y: cy - (Rp * t) / tmax - 2, style: "font-size:9px" }, polar).textContent = `${t}°`; }
  const toScr = (r, phi) => [cx - r * Math.sin(phi * D2R), cy - r * Math.cos(phi * D2R)];
  const curve = (tms, z) => { let d = ""; for (let phi = 0; phi <= 360; phi += 5) { const [x, y] = toScr((Rp * coneTmAt(phi, z)) / tmax, phi); d += `${phi ? "L" : "M"}${x.toFixed(1)},${y.toFixed(1)}`; } return d; };
  for (const z of C5.z) if (z > -40) svg("path", { d: curve(null, z), fill: "none", stroke: "#3a3a3a", "stroke-width": 1 }, polar);
  const curCurve = svg("path", { fill: "rgba(110,163,124,0.12)", stroke: SAGE, "stroke-width": 2.4 }, polar);
  const curDot = svg("circle", { r: 4, fill: "#fff" }, polar);
  for (const [t, phi, anc] of [["front", 0, "middle"], ["back", 180, "middle"], ["left", 90, "start"], ["right", 270, "end"]]) { const [x, y] = toScr(Rp + 10, phi); svg("text", { x: anc === "start" ? 2 : anc === "end" ? W - 2 : x, y: y + 4, "text-anchor": anc, style: "font-size:9.5px" }, polar).textContent = t; }
  // shell pieces from above, in the body frame at body_yaw 0 (world = T_bd0 · body_down)
  const shellSvg = svg("svg", { width: W, height: H }, $("#cone-shell", el));
  const Ti = D.geometry.T_bd0_inv, tt = [Ti[0][3], Ti[1][3], Ti[2][3]];
  const toW = (v) => { const d = [v[0] - tt[0], v[1] - tt[1], v[2] - tt[2]]; return [0, 1, 2].map((i) => Ti[0][i] * d[0] + Ti[1][i] * d[1] + Ti[2][i] * d[2]); };
  const sc = 1.15;
  const hull2 = (P) => { P = P.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]); const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); const lo = [], up = []; for (const p of P) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); } for (const p of P.slice().reverse()) { while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); } return lo.slice(0, -1).concat(up.slice(0, -1)); };
  const TINTS = ["#6ea37c", "#c96a45", "#d9a441", "#7a9cc6", "#b49ad8", "#5fb3a8", "#d77fa1"];
  D.geometry.shell.forEach((p, i) => {
    const pts = hull2(p.v.map(toW).map((w) => [cx - w[1] / sc, cy - w[0] / sc]));
    svg("path", { d: "M" + pts.map((q) => q.map((v) => v.toFixed(1)).join(",")).join("L") + "Z", fill: TINTS[i], "fill-opacity": 0.35, stroke: TINTS[i], "stroke-width": 1.2 }, shellSvg);
  });
  for (const [t, x, y, anc] of [["front", cx, 10, "middle"], ["back", cx, H - 3, "middle"], ["left", 2, cy, "start"], ["right", W - 2, cy, "end"]]) svg("text", { x, y, "text-anchor": anc, style: "font-size:9.5px" }, shellSvg).textContent = t;
  svg("circle", { cx, cy, r: 2.5, fill: "#fff" }, shellSvg);
  // text from the data
  const row = (z) => C5.tm[C5.z.indexOf(z)];
  const rng = (z) => `${fr(Math.min(...row(z)), 1)} to ${fr(Math.max(...row(z)), 1)}°`;
  $("#cone-open", el).textContent = `It opens as the head goes up: the largest tilt is ${rng(10)} at z = +10 mm, ${rng(0)} at z = 0, ${rng(-20)} at z = −20 mm, and 0° at z = −40 mm.`;
  const r0 = row(0), v2 = D.strategies.cone_v2;
  const el0 = v2 ? v2.ellipse[v2.z.indexOf(0)] : null;
  $("#cone-squash", el).textContent = `It is not round. At z = 0 the head can tilt ${fr(r0[6], 0)}° to its left and ${fr(r0[18], 0)}° to its right, but only ${fr(r0[0], 0)}° forward and ${fr(r0[12], 0)}° back. From above, the shell opening is also narrower from front to back than from side to side. Thus the table already contains the shorter axis along x` + (el0 ? `: an ellipse with semi-axes ${fr(el0[1], 1)}° (front-back) and ${fr(el0[2], 1)}° (sideways) fits it within 1.5° rms.` : ".");
  verdict("#v-cone", `It ignores x, y and yaw. It does not find ${ST.cone.missed_hits.join(", ")}, and it flags downcast1 and waiting. ${ST.cone.labels_ok}/13 labels correct. The next slide tries x, y and yaw terms.`);
  impact("#i-cone", "cone");
  function frame(now) {
    raf = 0;
    if (!isActive(el)) return;
    const t = (now - t0) / 1000;
    if (autoZ) zIn.value = (-14 + 24 * Math.sin((t / 12) * 2 * Math.PI)).toFixed(1);
    const z = +zIn.value, phi = ((t / 6) * 360) % 360;
    const th = Math.max(0, coneTmAt(phi, z));
    const q = tiltPoseQ(th, phi, z);
    const r = view.setPose(q);
    const apex = new THREE.Vector3(0, 0, z + Z0);
    drawCone(coneGroup, apex, z);
    headAxisArrow(coneGroup, q, apex, 0xd9a441);
    view.render();
    $("#cone-zv", el).textContent = `${fr(z, 1)} mm`;
    $("#cone-overlay", el).innerHTML = `z ${fr(z, 1)} mm · direction φ ${fr(phi, 0)}° · tilt at the limit ${fr(th, 1)}° · mesh gap there ${fr(r.d, 1)} mm`;
    curCurve.setAttribute("d", curve(null, z) + "Z");
    const [dx, dy] = toScr((Rp * th) / tmax, phi);
    curDot.setAttribute("cx", dx); curDot.setAttribute("cy", dy);
    raf = requestAnimationFrame(frame);
  }
  onSlideVisible(el, () => { view.resize(); if (!raf) raf = requestAnimationFrame(frame); });
  raf = requestAnimationFrame(frame);
};

INIT["Strategy: improved cone"] = (el) => {
  const view = new RobotView($("#cone2-view", el), ctx, { visual: false, headOpacity: 0.2, camera: [460, -520, 360], targetZ: 190 });
  const coneGroup = new THREE.Group();
  view.scene.add(coneGroup);
  const Z0 = D.geometry.head_z_offset;
  function show(n) {
    const m = C5.moves[n], q = m.q;
    const r = view.setPose(q);
    const apex = new THREE.Vector3(q[0], q[1], q[2] + Z0);
    drawCone(coneGroup, apex, q[2]);
    headAxisArrow(coneGroup, q, apex, m.flag ? 0xc96a45 : 0x6ea37c);
    view.render();
    const d0 = model.clearance([0, 0, q[2], q[3], q[4], q[5]]).d, d00 = model.clearance([0, 0, q[2], q[3], q[4], 0]).d;
    const hit = isHit(m.label), right = m.flag === hit;
    let why;
    if (!right && m.flag) why = `The plain cone flags it, but at its real position (x ${fr(q[0], 0)} mm) the head is clear. At x = y = 0, the same tilt would be at ${fr(d0, 1)} mm.`;
    else if (!right) why = d0 < 5 && d00 >= 5 ? `The plain cone lets it through, because we made the cone at yaw 0. At yaw 0, this pose is at ${fr(d00, 1)} mm. At its real yaw of ${fr(q[5], 0)}°, it is at ${fr(d0, 1)} mm.` : `The plain cone lets it through. Without its offsets (x = y = 0), the gap would be ${fr(d0, 1)} mm. The offsets x ${fr(q[0], 0)}, y ${fr(q[1], 0)} mm change it to ${fr(r.d, 1)} mm.`;
    else why = m.flag ? "The plain cone flags it, and it did touch." : "The plain cone lets it through, and it did not touch.";
    $("#cone2-explain", el).innerHTML = `<b>${n}</b> (${LABEL_EN[m.label]}): ${why}`;
    $("#cone2-overlay", el).innerHTML = `<b>${n}</b> · tilt ${fr(m.tilt, 1)}° toward φ ${fr(m.phi, 0)}° · z ${fr(q[2], 0)} mm<br>mesh gap: ${fr(r.d, 1)} mm at the real pose, ${fr(d0, 1)} with x = y = 0, ${fr(d00, 1)} with x = y = yaw = 0`;
  }
  const b = $("#cone2-btns", el);
  for (const n of ["downcast1", "waiting", "dance2", "dance3", "fear1", "lonely1"]) button(b, n, isHit(C5.moves[n].label) ? "hit" : "nohit", null, { cone: n });
  radio(b, "cone", show);
  $("[data-cone=fear1]", b).classList.add("on");
  show("fear1");
  const V = D.strategies.cone_v2;
  if (V) {
    const NAME = { v0: "plain cone θmax(φ, z)", a: "(a) + x, y terms", b: "(b) + x, y, yaw terms", c: "(c) ellipse + x, y, yaw", d: "(d) rich terms, 30 coef." };
    const OFF = { none: "no offset", "label-fitted": "offset fitted on the 6 hits", calibrated: "offset for zero false-safe" };
    const rows = [["v0", "none"], ["a", "label-fitted"], ["b", "label-fitted"], ["c", "label-fitted"]];
    $("#cone2-table", el).innerHTML = `<tr><th>variant</th><th class="num">params</th><th class="num">Mac</th><th>offset</th><th class="num">labels</th><th>missed hits</th><th class="num">safe frames blocked</th><th class="num">unsafe frames let through</th></tr>` +
      rows.map(([k, o]) => { const v = V.variants[k], r = v.offsets[o]; return `<tr${k === "b" && o === "label-fitted" ? ' class="sel"' : ""}><td>${NAME[k]}</td><td class="num">${v.params}</td><td class="num">${fr(v.mac_us, 0)} µs</td><td>${OFF[o]} (${fr(r.delta, 1)}°)</td><td class="num">${r.labels_ok}/13</td><td>${r.missed_hits.join(", ") || "none"}</td><td class="num">${pct(r.false_unsafe)}</td><td class="num">${pct(r.missed_lib)}</td></tr>`; }).join("");
    const H = V.heldout, SP = V.split;
    const fsTxt = (x) => (x.fs ? `<span style="color:#e8867a">${x.fs.toLocaleString("en-US")}</span>, ${fr(x.worst_depth_below_margin, 1)} mm` : `<span style="color:#6ea37c">0</span>`);
    const hrows = [["b", "label-fitted"], ["c", "label-fitted"], ["b", "calibrated"], ["v0", "calibrated"]];
    $("#cone2-held", el).innerHTML = `<tr><th>variant, offset</th><th>uniform poses: FS, depth</th><th>near boundary: FS, depth</th><th>library, fit dances → test emotions</th><th class="num">FU uniform</th><th>candidate</th></tr>` +
      hrows.map(([k, o]) => {
        const h = H[`${k}|${o}`], spl = SP[`${k === "v0" ? "b" : k}|dance->emo`];
        const cand = (V.candidates || []).includes(`${k}|${o}`);
        const splTxt = k === "v0" || o === "calibrated" ? "–" : fsTxt(spl);
        return `<tr><td>${NAME[k]}, ${o === "calibrated" ? "zero false-safe offset" : "offset on the 6 hits"}</td><td>${fsTxt(h.uniform)}</td><td>${fsTxt(h.band)}</td><td>${splTxt}</td><td class="num">${pct(h.uniform.fu)}</td><td>${cand ? `yes, but it blocks ${pct(V.variants[k].offsets[o].false_unsafe, 0)} of safe library frames` : "no"}</td></tr>`;
      }).join("");
    const cal = ["v0", "a", "b", "c", "d"].map((k) => V.variants[k].offsets.calibrated.false_unsafe);
    const best = V.variants.b.offsets["label-fitted"];
    const hb = H["b|label-fitted"];
    $("#v-cone2", el).innerHTML = `A variant is a candidate only if it finds all hits on the 13 runs and lets through no held-out random pose below the margin. Variant (b) finds all hits (${best.labels_ok}/13). But it lets through ${hb.uniform.fs.toLocaleString("en-US")} held-out poses that are below 5 mm on the mesh, the worst ${fr(hb.uniform.worst_depth_below_margin, 1)} mm below the margin, and ${pct(best.missed_lib)} of such library frames. Only the plain cone with the zero-false-safe offset passes the rule, and it blocks ${pct(V.variants.v0.offsets.calibrated.false_unsafe, 0)} of safe library frames. Ruled out: no closed-form cone is a usable candidate.`;
  }
  onSlideVisible(el, () => view.resize());
};

INIT["Where safeshell sits"] = (el) => {
  const s = svg("svg", { width: 1192, height: 250 }, $("#ss-diagram", el));
  const defs = svg("defs", {}, s);
  const mk = svg("marker", { id: "arr3", viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: "auto" }, defs);
  svg("path", { d: "M0,0L10,5L0,10z", fill: "#8a8a8a" }, mk);
  const box = (x, y, w, h, t, lines, col, dash) => {
    svg("rect", { x, y, width: w, height: h, rx: 12, fill: "#000", stroke: col || "#4a4a4a", "stroke-width": 1.4, "stroke-dasharray": dash || "" }, s);
    svg("text", { x: x + 12, y: y + 22, "font-size": 14, "font-weight": 800, fill: "#fff", "font-family": "Archivo" }, s).textContent = t;
    lines.forEach((l, i) => (svg("text", { x: x + 12, y: y + 41 + i * 15, "font-size": 11.5, fill: "#c9c9c9" }, s).textContent = l));
  };
  const arrow = (x1, y1, x2, y2) => svg("path", { d: `M${x1},${y1}L${x2},${y2}`, stroke: "#8a8a8a", "stroke-width": 1.6, fill: "none", "marker-end": "url(#arr3)" }, s);
  // inputs
  box(10, 6, 290, 48, "Python app (SDK)", ["the app: set_target, goto_target"], SAGE);
  box(10, 62, 290, 64, "Other inputs", ["remote SDK, JS/WebRTC apps, dashboard,", "mobile app, REST, recorded moves"]);
  box(10, 134, 290, 48, "Joint-space commands", ["set_head_joints, goto_joint_positions"], null, "4 3");
  box(10, 190, 290, 48, "Raw motor packets", ["/api/move/ws/raw/write"], null, "2 4");
  box(370, 40, 270, 120, "Daemon", ["poses from every input", "+ face tracking", "+ speech wobble", "= final pose"]);
  box(720, 40, 190, 120, "IK", ["AnalyticalKinematics", "(Rust)", "yaw limits only"], AMBER);
  box(990, 40, 190, 120, "Motors", ["motor controller (Rust)", "joint limits"]);
  arrow(300, 30, 368, 80); arrow(300, 94, 368, 100); arrow(640, 100, 718, 100); arrow(910, 100, 988, 100);
  svg("path", { d: "M300,158 C650,190 900,190 928,112", stroke: "#8a8a8a", "stroke-width": 1.4, fill: "none", "stroke-dasharray": "4 3", "marker-end": "url(#arr3)" }, s);
  svg("text", { x: 600, y: 196, "font-size": 11, fill: "#8a8a8a" }, s).textContent = "joint targets: no IK, they come in before (c)";
  svg("path", { d: "M300,214 C800,236 1060,236 1084,166", stroke: "#5a5a5a", "stroke-width": 1.2, fill: "none", "stroke-dasharray": "2 4", "marker-end": "url(#arr3)" }, s);
  svg("text", { x: 820, y: 238, "font-size": 11, fill: "#6a6a6a" }, s).textContent = "directly to the motor bus";
  const pin = (x, y, l, col) => { svg("circle", { cx: x, cy: y, r: 13, fill: col }, s); svg("text", { x, y: y + 5, "text-anchor": "middle", "font-size": 13, "font-weight": 800, fill: "#000" }, s).textContent = l; };
  pin(286, 24, "a", SAGE);
  pin(679, 100, "b", SAGE);
  pin(950, 100, "c", AMBER);
};

// ------------------------------------------------------------------ plane
// ------------------------------------------------------------------ primitives
// ------------------------------------------------------------------ 6D table, explained on a 2D slice
INIT["Strategy: 6D table"] = (el) => {
  const T = D.table_slice;
  const RN = T.roll_nodes, PN = T.pitch_nodes, fine = T.fine, nodes = T.nodes;
  const npts = T.shape.reduce((a, b) => a * b, 1);
  $("#tab-size", el).textContent = `Grid sizes ${T.shape.join(" × ")} (x, y, z, roll, pitch, yaw) give ${npts.toLocaleString("en-US")} grid points. At 2 bytes each (int16, 0.1 mm steps) that is ${fr(T.mb, 0)} MB, computed in 108 s.`;
  const bil = (r, p) => {
    const i = Math.max(0, Math.min(RN.length - 2, Math.floor((r - RN[0]) / (RN[1] - RN[0]))));
    const j = Math.max(0, Math.min(PN.length - 2, Math.floor((p - PN[0]) / (PN[1] - PN[0]))));
    const u = (r - RN[i]) / (RN[1] - RN[0]), v = (p - PN[j]) / (PN[1] - PN[0]);
    return nodes[j][i] * (1 - u) * (1 - v) + nodes[j][i + 1] * u * (1 - v) + nodes[j + 1][i] * (1 - u) * v + nodes[j + 1][i + 1] * u * v;
  };
  const Z = fine.map((p) => fine.map((r) => bil(r, p) - T.delta));
  let mark;
  const hm = heatmap($("#tab-heat", el), {
    xs: fine, ys: fine, Z, M: 5, w: 420, h: 420, xlabel: "roll [°]", ylabel: "pitch [°]",
    contours: [{ Z: T.exact, level: 5, color: WHITE, width: 2 }, { Z, level: 5, color: SAGE, width: 2.2, dash: "6 3" }],
    overlay: (s, X, Y) => {
      for (const r of RN) svg("line", { x1: X(r), x2: X(r), y1: Y(fine[0]), y2: Y(fine[fine.length - 1]), stroke: "#000", "stroke-opacity": 0.45, "stroke-width": 0.7 }, s);
      for (const p of PN) svg("line", { y1: Y(p), y2: Y(p), x1: X(fine[0]), x2: X(fine[fine.length - 1]), stroke: "#000", "stroke-opacity": 0.45, "stroke-width": 0.7 }, s);
      RN.forEach((r, i) => PN.forEach((p, j) => svg("circle", { cx: X(r), cy: Y(p), r: 1.5, fill: nodes[j][i] < 5 ? HIT : "#ccc" }, s)));
      mark = svg("circle", { r: 6, fill: "none", stroke: "#fff", "stroke-width": 2 }, s);
    },
  });
  // the 6 pose values: 4 fixed for this slice, roll and pitch movable
  const view = new RobotView($("#tab-view", el), ctx, { visual: false, witness: false, camera: [380, -420, 300], targetZ: 160 });
  const B = T.base, q = [B.x, B.y, B.z, 20, 20, B.yaw];
  const AX = [["x", -32, 32, 8, "mm"], ["y", -40, 40, 10, "mm"], ["z", -50, 40, 5, "mm"], ["roll", -40, 40, 5, "°"], ["pitch", -40, 40, 5, "°"], ["yaw", -90, 90, 5, "°"]];
  const box = $("#tab-axes", el);
  const outs = [];
  AX.forEach(([n, lo, hi, step, u], i) => {
    const row = document.createElement("div");
    row.className = "slider";
    row.style.gridTemplateColumns = "42px 1fr 64px";
    const free = n === "roll" || n === "pitch";
    row.innerHTML = `<span>${n}</span><input type="range" min="${lo}" max="${hi}" step="0.5" value="${q[i]}" ${free ? "" : "disabled"} list="tab-dl-${n}"><output></output><datalist id="tab-dl-${n}">${Array.from({ length: Math.round((hi - lo) / step) + 1 }, (_, k) => `<option value="${lo + k * step}"></option>`).join("")}</datalist>`;
    box.appendChild(row);
    const inp = $("input", row);
    outs.push($("output", row));
    if (free) inp.addEventListener("input", () => { q[i] = +inp.value; update(); });
  });
  const note = document.createElement("p");
  note.className = "tiny";
  note.textContent = "The grey sliders do not move on this slice. The tick marks are the grid steps. Move roll and pitch to go across the slice.";
  box.appendChild(note);
  const update = () => {
    AX.forEach(([n, , , , u], i) => (outs[i].textContent = `${fr(q[i], 1)} ${u}`));
    const r = view.setPose(q);
    mark.setAttribute("cx", hm.X(q[3])); mark.setAttribute("cy", hm.Y(q[4]));
    $("#tab-text", el).textContent = `At roll ${fr(q[3], 1)}°, pitch ${fr(q[4], 1)}°, the table reads ${fr(bil(q[3], q[4]) - T.delta, 1)} mm. The exact mesh distance is ${fr(r.d, 1)} mm. The table subtracts δ = ${fr(T.delta, 2)} mm, calibrated for zero false-safe. It flags ${pct(ST.table6_lin.flag_share)} of library frames (mesh: ${pct(ST.mesh.flag_share)}).`;
  };
  update();
  $("#v-table", el).innerHTML = "Kept as a fallback, not as the check. In Python, it is not faster than GJK (294 µs vs ~180 µs estimated on the robot). We must make it again after each geometry calibration. It stays an option for a native projection step.";
  $("#v-table", el).style.borderLeftColor = AMBER;
  impact("#i-table", "table6_lin");
  onSlideVisible(el, () => view.resize());
};

INIT["Ruled out"] = (el) => {
  const P = D.geometry.plane, tops = D.geometry.shell_tops;
  const rows = [
    ["plane", "Plane under the head", `It cannot represent a rim. At neutral, the bottom of the head (${fr(P.neutral_lowest_reduced, 0)} mm) is already below the highest rim top (${fr(Math.max(...tops), 0)} mm). Thus it flags neutral (${fr(P.neutral_clearance, 1)} mm). Also, the contacts are on the side.`],
    ["placo", "Placo shapes (Pollen's engine option: cylinder, discs, boxes)", `The shapes are different from the printed shell. They do not agree with the labels on ${ST.placo.wrong.join(", ")}. Placo IK with collision costs 3.64 ms per tick on the robot, 18 % of a tick.`],
    ["capsule", "Capsule + spheres", "The capsule around the head is too cautious, so it blocks large parts of normal motion."],
    ["table4", "Clearance table without x and y (4D)", "4D: the table keeps only z, roll, pitch and yaw, and uses the worst case over x and y. x moves the limit by several degrees, so the worst case blocks most motion."],
    ["table6_nn", "Clearance table, nearest cell (6D)", "It reads the smallest value at the corners of the grid cell around the pose. Thus it blocks a full 5° cell when one of its corners is near. It is the fastest check that we measured (31 µs on the robot)."],
  ];
  $("#ro-table", el).innerHTML = `<tr><th>option</th><th>why we ruled it out</th><th class="num">safe frames blocked</th><th class="num">labels</th></tr>` +
    rows.map(([k, n, why]) => { const r = ST[k]; return `<tr><td style="color:#fff;width:230px">${n}</td><td>${why}</td><td class="num" style="width:170px"><span class="impact"><span class="bar" style="width:${Math.max(2, Math.round(90 * r.false_unsafe))}px"></span></span>${pct(r.false_unsafe)}</td><td class="num">${r.labels_ok}/13</td></tr>`; }).join("");
};

// ------------------------------------------------------------------ GJK
INIT["Strategy: GJK"] = (el) => {
  const view = new RobotView($("#gjk-view", el), ctx, { visual: false, camera: [500, -400, 380] });
  const P = D.geometry.plane;
  const hull32 = HeadShellModel.hull(P.hull32);
  const red = new THREE.Mesh(hullGeometry(P.hull32), new THREE.MeshStandardMaterial({ color: 0xb49ad8, transparent: true, opacity: 0.45, flatShading: true, depthWrite: false }));
  red.add(new THREE.LineSegments(new THREE.EdgesGeometry(hullGeometry(P.hull32)), new THREE.LineBasicMaterial({ color: 0xd8c8f0 })));
  red.visible = false;
  view.head.group.add(red);
  let mode = "full", q = worstQ("dance2"), name = "dance2";
  const update = () => {
    const r = view.setPose(q);
    const r32 = model.clearance(q, { hull: hull32 });
    view.head.mesh.visible = mode === "full";
    red.visible = mode === "r32";
    view.render();
    $("#gjk-overlay", el).innerHTML = `<b>${name}</b> · ${fmtQ(q)}<br>full head: <b>${fr(r.d, 1)} mm</b> (piece ${D.geometry.shell[r.piece].name}) · 32 vertices, minus the 7.0 mm error: <b>${fr(r32.d - P.err, 1)} mm</b>`;
  };
  radio(el, "gjk", (k) => { mode = k; update(); });
  const pre = $("#gjk-presets", el);
  for (const n of ["dance2", "dance3", "fear1", "lonely1", "dying1", "downcast1", "waiting", "amazed1"]) button(pre, n, isHit(D.runs[n].label) ? "hit" : "nohit", () => { q = worstQ(n); name = n; update(); });
  update();
  verdict("#v-gjk", `${ST.gjk.labels_ok}/13 labels correct. The only error is waiting, in the rest region, which the margin map handles.`, true);
  impact("#i-gjk", "gjk");
  onSlideVisible(el, () => view.resize());
};

// ------------------------------------------------------------------ comparison and decision
// a check "misses" if it passes a recorded hit or a library frame that the mesh puts under 5 mm
const missesAny = (k) => ST[k].missed_hits.length > 0 || (ST[k].missed_lib || 0) > 0.0005;
const ROWS = [
  // key, name, mac, robot, robotEst, verdict
  ["axis", "Per-axis limits (yaw limits: Pollen)", "–", "–", false, "does not find 5 of 6 hits"],
  ["cone", "Tilt cone θmax(φ, z)", "13 µs", "–", false, "ignores x, y, yaw"],
  ["cone2", "Improved cone (x, y, yaw terms)", "15 µs", "–", false, "lets through 21 % of frames below 5 mm"],
  ["plane", "Plane under the head (32 v.)", "5.3 µs", "~60 µs", true, "flags neutral"],
  ["placo", "Placo shapes (Pollen, IK + collision)", "265 µs", "3.64 ms", false, "does not agree with 3 labels, 18 % of a tick"],
  ["capsule", "Capsule + spheres", "30 µs", "320 µs", false, "capsule too cautious"],
  ["table6_nn", "Clearance table, nearest cell (6D)", "3.5 µs", "31 µs", false, "whole cells blocked"],
  ["table4", "Clearance table without x and y (4D)", "10 µs", "87 µs", false, "x moves the limit"],
  ["table6_lin", "Clearance table (6D), multilinear", "38 µs", "294 µs", false, "33 MB, made again at each calibration"],
  ["gjk", "GJK, full head vs 7 pieces", "16 µs", "~180 µs", true, "kept"],
];
INIT["Comparison"] = (el) => {
  $("#sum-mesh", el).textContent = pct(ST.mesh.flag_share);
  // Parse a cost string to µs; null when not measured.
  const us = (t) => { const m = /([\d.]+)\s*(µs|ms)/.exec(t); return m ? parseFloat(m[1]) * (m[2] === "ms" ? 1000 : 1) : null; };
  // Per column: value getter and direction (-1 = lower is better, +1 = higher is better).
  const cols = [
    (k, row) => us(row[2]), (k, row) => us(row[3]),
    (k) => ST[k].flag_share, (k) => ST[k].false_unsafe,
    (k) => -ST[k].labels_ok, () => null,
  ];
  // Flagged share and false-unsafe only mean something for checks that miss no hit:
  // flagging less than the mesh floor just means missing contacts.
  const safeOnly = [false, false, true, true, false, false];
  // Rank by distinct value: best value -> "best", next distinct value -> "second".
  const rankOf = cols.map((get, ci) => {
    const vals = ROWS.filter((row) => !safeOnly[ci] || !missesAny(row[0])).map((row) => get(row[0], row)).filter((v) => v !== null && !Number.isNaN(v));
    const uniq = [...new Set(vals.map((v) => +v.toFixed(6)))].sort((a, b) => a - b);
    return (v) => (v === null || Number.isNaN(v)) ? "" : (+v.toFixed(6) === uniq[0] ? "best" : (+v.toFixed(6) === uniq[1] ? "second" : ""));
  });
  const td = (ci, k, row, html, extra = "") => { const r = (safeOnly[ci] && missesAny(k)) ? "" : rankOf[ci](cols[ci](k, row)); return `<td class="num${extra}${r ? " " + r : ""}">${html}</td>`; };
  $("#summary-table", el).innerHTML = `<tr><th>strategy</th><th class="num">Mac ↓</th><th class="num">robot (CM4) ↓</th><th class="num">library frames flagged ↓</th><th class="num">false-unsafe ↓</th><th class="num">labels ↑</th><th>missed hits ↓</th><th>why not, or why kept</th></tr><tr class="dir"><td></td><td class="num">time per check</td><td class="num">time per check</td><td class="num">nearest to the 11.2 % minimum</td><td class="num">safe frames blocked</td><td class="num">runs with the correct class</td><td>must be none</td><td></td></tr>` +
    ROWS.map((row) => { const [k, n, mac, rob, est, why] = row; const r = ST[k]; return `<tr${k === "gjk" ? ' class="chosen"' : ""}><td>${n}</td>${td(0, k, row, mac)}${td(1, k, row, rob + (est ? " (est.)" : ""), est ? " est" : "")}${td(2, k, row, pct(r.flag_share))}${td(3, k, row, pct(r.false_unsafe, r.false_unsafe < 0.01 ? 2 : 1))}${td(4, k, row, r.labels_ok + "/13")}${td(5, k, row, r.missed_hits.join(", ") || "none", "").replace('class="num', 'class="')}<td>${why}</td></tr>`; }).join("") +
    `<tr class="ref"><td>reference: exact coal distance on the meshes</td><td class="num">31 µs</td><td class="num est">≈0.40 ms (est.)</td><td class="num">${pct(ST.mesh.flag_share)}</td><td class="num">0 %</td><td class="num">${ST.mesh.labels_ok}/13</td><td>none</td><td>same model as GJK</td></tr>`;
};
INIT["Decision"] = (el) => {
  const gate = (k) => {
    const r = ST[k];
    const g1 = r.missed_hits.length === 0;
    const g2 = (r.missed_lib || 0) <= 0.0005;
    const g3 = k !== "placo";
    return [g1, g2, g3];
  };
  const cell = (ok, txt) => `<td><span class="tag ${ok ? "ok" : "bad"}">${ok ? "pass" : "fail"}</span> <span class="tiny">${txt}</span></td>`;
  $("#gates-table", el).innerHTML = `<tr><th>strategy</th><th>finds all hits (13 runs)</th><th>lets through no library frame below 5 mm</th><th>fits in the tick budget</th></tr>` +
    ROWS.map(([k, n, , rob]) => { const [g1, g2, g3] = gate(k); return `<tr><td>${n}</td>${cell(g1, g1 ? "" : `does not find ${ST[k].missed_hits.length}`)}${cell(g2, g2 ? "" : pct(ST[k].missed_lib))}${cell(g3, rob === "–" ? "" : rob)}</tr>`; }).join("");
  const left = ROWS.filter(([k]) => gate(k).every(Boolean)).map(([k, n]) => [k, n]).sort((a, b) => ST[a[0]].false_unsafe - ST[b[0]].false_unsafe);
  const extra = {
    gjk: ["~180 µs (est.)", "not measured", "0.1 MB; coal through the Placo extra, or the native port", "the margin map applies directly"],
    table6_lin: ["294 µs", "2.6 ms (Python, 8 bisections)", "33 MB data file", "make again (108 s) at each calibration"],
    table6_nn: ["31 µs", "–", "33 + 33 MB", "make again at each calibration"],
    capsule: ["320 µs", "–", "20 KB", "fit the spheres again"],
    table4: ["87 µs", "–", "0.4 MB", "make again at each calibration"],
    plane: ["~60 µs (est.)", "–", "1 KB", "fit the plane again"],
  };
  $("#rank-table", el).innerHTML = `<tr><th>#</th><th>strategy</th><th class="num">safe frames lost</th><th>check, robot</th><th>projection, robot</th><th>memory, packaging</th><th>calibration</th></tr>` +
    left.map(([k, n], i) => { const e = extra[k] || ["", "", "", ""]; return `<tr${k === "gjk" ? ' class="chosen"' : ""}><td>${i + 1}</td><td>${n}</td><td class="num">${pct(ST[k].false_unsafe, ST[k].false_unsafe < 0.01 ? 2 : 1)}</td><td>${e[0]}</td><td>${e[1]}</td><td>${e[2]}</td><td>${e[3]}</td></tr>`; }).join("");
};

// ------------------------------------------------------------------ overshoot
INIT["Targets vs measured"] = (el) => {
  const view = new RobotView($("#ov-view", el), ctx, { visual: false, camera: [470, -430, 320] });
  const ghost = view.addGhost(0xb49ad8, 0.3);
  let n = "fear1", chart;
  const frame = (k) => {
    const r = D.runs[n];
    const res = view.setPose(r.Q[k]);
    view.setPose(r.QT[k], ghost);
    chart.cursor(r.t[k]);
    $("#ov-time", el).textContent = `t = ${fr(r.t[k], 2)} s`;
    $("#ov-overlay", el).innerHTML = `<b>${n}</b> (${LABEL_EN[r.label]}) · measured ${fr(res.d, 1)} mm · target ${fr(r.dt[k], 1)} mm`;
  };
  const pl = player(el, { range: $("#ov-t", el), playBtn: $("#ov-play", el), n: 2, onFrame: frame });
  const select = (name) => {
    n = name;
    const r = D.runs[n];
    chart = lineChart($("#ov-chart", el), { w: 520, h: 250, xlabel: "t [s]", ylabel: "gap [mm]", series: [{ x: r.t, y: r.dt, color: PURPLE, dash: "5 3" }, { x: r.t, y: r.dm, color: WHITE }], hlines: [{ y: 5, label: "5 mm", color: AMBER }] });
    pl.set(r.t.length);
    $("#ov-t", el).value = r.worst;
    frame(r.worst);
  };
  const box = $("#ov-moves", el);
  for (const m of ["fear1", "downcast1", "relief1", "lonely1", "dance2", "waiting"]) button(box, m, isHit(D.runs[m].label) ? "hit" : "nohit", null, { ov: m });
  radio(box, "ov", select);
  $("[data-ov=fear1]", box).classList.add("on");
  select("fear1");
  onSlideVisible(el, () => view.resize());
};

INIT["Margin per region"] = (el) => {
  const view = new RobotView($("#rest-view", el), ctx, { visual: true, inflated: true, camera: [430, -560, 300], targetZ: 150 });
  const poses = { sleep: ["SDK sleep pose", D.meta.sleep_q], waiting: ["waiting, measured frame with the smallest gap (no hit)", worstQ("waiting")], fear1: ["fear1, measured frame with the smallest gap (hit)", worstQ("fear1")], neutral: ["neutral", [0, 0, 0, 0, 0, 0]] };
  const set = (k) => {
    const r = view.setPose(poses[k][1]);
    $("#rest-overlay", el).innerHTML = `<b>${poses[k][0]}</b><br>${fmtQ(poses[k][1])}<br>model gap: <b>${fr(r.d, 1)} mm</b>`;
  };
  radio(el, "rest", set);
  $("#rest-inf", el).onchange = (e) => view.setInflated(e.target.checked);
  set("sleep");
  onSlideVisible(el, () => view.resize());
};

// ------------------------------------------------------------------ filter response
const MODE_EN = { hold: "hold", project: "project + ramp", scale: "scale to neutral" };
const MODE_DESC = {
  hold: "When the target is below the margin, the output stays on the last safe output. The head stops, then jumps when a distant target becomes safe again. The daemon already does this when IK fails.",
  project: "The filter pushes the unsafe target along the gap gradient until it gets to the margin. Thus the output slides along the boundary, near the request. When the request is safe again, the deviation decreases along a ramp and does not jump.",
  scale: "The output is α·q with the largest α in [0, 1] that is safe (q in mm and degrees, toward the neutral pose at 21.8 mm). It always has a value, but it makes the full gesture smaller, toward neutral.",
};
INIT["Filter response"] = (el) => {
  const F = D.filter;
  $("#fl-ramp", el).textContent = fr(F.ramp, 0);
  const vReq = new RobotView($("#fl-req", el), ctx, { visual: false, witness: false, camera: [430, -470, 320] });
  const vOut = new RobotView($("#fl-out", el), ctx, { visual: false, witness: false, camera: [430, -470, 320] });
  const ghost = vOut.addGhost(0xb49ad8, 0.22);
  vReq.controls.addEventListener("change", () => { vOut.camera.position.copy(vReq.camera.position); vOut.controls.target.copy(vReq.controls.target); vOut.controls.update(); });
  let n = "lonely1", mode = "project", chart;
  const frame = (k) => {
    const R = F.runs[n], O = R.modes[mode];
    vReq.setPose(R.R[k]);
    vOut.setPose(O.O[k]);
    vOut.setPose(R.R[k], ghost);
    chart.cursor(R.t[k]);
    $("#fl-time", el).textContent = `t = ${fr(R.t[k], 2)} s · requested ${fr(R.d_req[k])} mm · filtered ${fr(O.d[k])} mm`;
  };
  const pl = player(el, { range: $("#fl-t", el), playBtn: $("#fl-play", el), n: 2, onFrame: frame });
  const redraw = (keep) => {
    const R = F.runs[n], O = R.modes[mode];
    $("#fl-mode-name", el).textContent = `· ${MODE_EN[mode]}`;
    $("#fl-desc", el).innerHTML = MODE_DESC[mode] + (n === "fear1" ? `<div class="note red" style="margin-top:6px">The targets of fear1 never go below ${fr(Math.min(...R.d_req))} mm, so none of the three responses changes them at 5 mm. On the robot, the measured pose came within ${fr(Math.min(...R.d_meas))} mm and touched. The target numbers are not verified (body yaw replaced).</div>` : "");
    const lo = Math.max(-40, Math.min(...R.d_req, ...O.seg) - 2);
    chart = lineChart($("#fl-chart", el), {
      w: 760, h: 170, xlabel: "t [s]", ylabel: "gap [mm]", ylim: [lo, Math.max(...R.d_req, ...R.d_meas) + 2],
      series: [{ x: R.t, y: R.d_meas, color: WHITE, width: 1.1, dash: "2 3" }, { x: R.t, y: R.d_req, color: PURPLE, dash: "5 3" }, { x: R.t, y: O.seg, color: "#666", width: 1.2 }, { x: R.t, y: O.d, color: SAGE, width: 2.2 }],
      hlines: [{ y: F.margin, label: "5 mm", color: AMBER }],
    });
    const rows = [["ticks changed", (s) => `${s.mod_ticks} / ${s.n}`], ["largest deviation", (s) => `${fr(s.max_dev_mm)} mm / ${fr(s.max_dev_deg)}°`], ["smallest output gap", (s) => `${fr(s.min_out, 2)} mm`], ["smallest gap on segments", (s) => `${fr(s.min_seg, 2)} mm`], ["jump at release (mm/° norm)", (s) => (s.release_jump ? `${fr(s.release_jump)} (request ${fr(s.release_jump_req)})` : "–")]];
    $("#fl-stats", el).innerHTML = `<tr><th></th>${["hold", "project", "scale"].map((m) => `<th${m === mode ? ' style="color:#fff"' : ""}>${MODE_EN[m]}</th>`).join("")}</tr>` +
      rows.map(([lab, f]) => `<tr><td class="tiny">${lab}</td>${["hold", "project", "scale"].map((m) => `<td class="num" style="font-size:11.5px">${f(R.modes[m].stats)}</td>`).join("")}</tr>`).join("");
    if (!keep) { pl.set(R.t.length); const k0 = R.d_req.indexOf(Math.min(...R.d_req)); $("#fl-t", el).value = k0; frame(k0); }
    else frame(+$("#fl-t", el).value);
  };
  const mv = $("#fl-moves", el);
  for (const m of Object.keys(F.runs)) button(mv, m, (isHit(F.runs[m].label) ? "hit" : "nohit") + (m === n ? " on" : ""), null, { flmove: m });
  radio(mv, "flmove", (m) => { n = m; redraw(false); });
  radio(el.querySelector(".panel"), "flmode", (m) => { mode = m; redraw(true); });
  redraw(false);
  onSlideVisible(el, () => { vReq.resize(); vOut.resize(); });
};

INIT["Slack, gate, segment"] = (el) => {
  const S = D.segment;
  lineChart($("#seg-chart", el), { w: 540, h: 250, xlabel: "position along the segment", ylabel: "gap [mm]", series: [{ x: S.s, y: S.d, color: SAGE, width: 2.4 }], hlines: [{ y: 5, label: "5 mm", color: AMBER }], ylim: [3, 6.5] });
  const mn = Math.min(...S.d), dy = D.filter.runs.dying1.modes.project.stats;
  $("#seg-text", el).innerHTML = `A straight line in pose (mm and degrees) between two poses at ${fr(S.d[0], 2)} and ${fr(S.d[S.d.length - 1], 2)} mm goes down to ${fr(mn, 2)} mm. Pose A: ${fmtQ(S.a)}. Pose B: ${fmtQ(S.b)}. On dying1, the projection prototype keeps every output at ${fr(dy.min_out, 2)} mm or more. But one segment between outputs goes down to ${fr(dy.min_seg, 2)} mm.`;
};

// ------------------------------------------------------------------ gentle contact (illustration)
INIT["Gentle contact"] = (el) => {
  const cv = $("#gc-canvas", el);
  const ctx2 = cv.getContext("2d");
  const DT = 1 / 60, TEND = 9;
  // requested: approach at 18 u/s until the gap would be -8, press, slide sideways at 14 u/s from t = 3.5 s to 7 s, then retreat
  const req = (t) => ({ gap: Math.max(-8, 40 - 18 * t) + (t > 7 ? 18 * (t - 7) : 0), side: t < 3.5 ? 0 : 14 * (Math.min(t, 7) - 3.5) });
  function simulate(mode) {
    const out = [];
    let gap = 40, side = 0;
    for (let t = 0; t <= TEND; t += DT) {
      const r = req(t);
      if (mode === "hard") { gap = Math.max(r.gap, 5); side = r.side; }
      else {
        const k = 1.6, vmin = 1.2, band = 2, vtan = 2.5;
        const want = Math.max(r.gap, 0);
        const vmax = k * gap + vmin; // approach speed limited by the remaining gap
        gap = want < gap ? Math.max(want, gap - vmax * DT, 0) : want;
        const ds = r.side - side;
        side += gap < band ? Math.sign(ds) * Math.min(Math.abs(ds), vtan * DT) : ds;
      }
      out.push({ t, gap, side, rg: r.gap });
    }
    for (let i = 1; i < out.length; i++) out[i].v = (out[i - 1].gap - out[i].gap) / DT;
    out[0].v = 0;
    return out;
  }
  const SIM = { hard: simulate("hard"), damper: simulate("damper") };
  let mode = "hard", t0 = performance.now(), raf = 0;
  const chartFor = (m) => lineChart($("#gc-chart", el), { w: 720, h: 130, pad: [20, 14, 22, 46], xlabel: "time", ylabel: "gap to the shell (illustration units)", ylim: [-10, 42], series: [{ x: SIM[m].map((p) => p.t), y: SIM[m].map((p) => p.rg), color: PURPLE, dash: "5 3" }, { x: SIM[m].map((p) => p.t), y: SIM[m].map((p) => p.gap), color: SAGE, width: 2 }], hlines: [{ y: 5, color: AMBER, label: "5 (hard margin)" }] });
  let chart = chartFor(mode);
  function draw(now) {
    raf = 0;
    if (!isActive(el)) return;
    const W = (cv.width = cv.clientWidth * 2), H = (cv.height = cv.clientHeight * 2);
    const tt = Math.max(0, Math.min(TEND, ((now - t0) / 1000) % (TEND + 1.5)));
    const S = SIM[mode], p = S[Math.min(S.length - 1, Math.round(tt / DT))], r = req(tt);
    ctx2.clearRect(0, 0, W, H);
    const wallX = W * 0.72, sc = 6, R = 90;
    ctx2.fillStyle = "#3a3a3a"; ctx2.fillRect(wallX, 30, 40, H - 60);
    ctx2.fillStyle = "#8a8a8a"; ctx2.font = "26px ui-monospace, Menlo"; ctx2.fillText("shell", wallX + 50, 60);
    if (mode === "hard") { ctx2.strokeStyle = "#d9a441"; ctx2.setLineDash([10, 8]); ctx2.beginPath(); ctx2.moveTo(wallX - 5 * sc, 30); ctx2.lineTo(wallX - 5 * sc, H - 30); ctx2.stroke(); ctx2.setLineDash([]); }
    else { ctx2.fillStyle = "rgba(110,163,124,0.15)"; ctx2.fillRect(wallX - 2 * sc, 30, 2 * sc, H - 30); }
    const y0 = H * 0.25;
    const circ = (gap, side, fill, stroke) => { ctx2.beginPath(); ctx2.arc(wallX - gap * sc - R, y0 + side * sc * 1.2, R, 0, 2 * Math.PI); ctx2.fillStyle = fill; ctx2.fill(); ctx2.strokeStyle = stroke; ctx2.lineWidth = 3; ctx2.stroke(); };
    circ(Math.max(r.gap, -15), r.side, "rgba(180,154,216,0.12)", "#b49ad8");
    const touching = p.gap < 0.3;
    circ(p.gap, p.side, touching ? "rgba(232,134,122,0.35)" : "rgba(110,163,124,0.3)", touching ? "#e8867a" : "#6ea37c");
    ctx2.fillStyle = "#c9c9c9"; ctx2.font = "26px Archivo, sans-serif";
    ctx2.fillText(mode === "hard" ? "hard margin: stops 5 units away, never touches" : "damper: slower as the gap closes, touches, slides slowly", 30, H - 40);
    ctx2.fillStyle = "#8a8a8a"; ctx2.font = "22px ui-monospace, Menlo";
    ctx2.fillText(`gap ${p.gap.toFixed(1)}   approach speed ${Math.max(0, p.v).toFixed(1)}   purple = requested`, 30, 50);
    chart.cursor(tt);
    raf = requestAnimationFrame(draw);
  }
  radio(el, "gc", (m) => { mode = m; chart = chartFor(m); t0 = performance.now(); });
  $("#gc-replay", el).onclick = () => { t0 = performance.now(); };
  onSlideVisible(el, () => { t0 = performance.now(); if (!raf) raf = requestAnimationFrame(draw); });
  raf = requestAnimationFrame(draw);
};

// ------------------------------------------------------------------ library study
INIT["Library study"] = (el) => {
  const L = D.library_study;
  const famOrder = ["emotion", "dance", "gesture (neutral)", "gesture (face down-left)", "gesture (face down-right)"];
  $("#lib-fam", el).innerHTML = `<tr><th>family</th><th class="num">moves</th><th class="num">moves changed</th><th class="num">ticks changed</th></tr>` +
    famOrder.map((f) => { const x = L.families[f]; return `<tr><td>${f}</td><td class="num">${x.moves}</td><td class="num">${x.touched}</td><td class="num">${pct(x.mod / x.ticks)}</td></tr>`; }).join("") +
    `<tr><td><b>emotions + dances</b></td><td class="num">${L.families.emotion.moves + L.families.dance.moves}</td><td class="num">${L.families.emotion.touched + L.families.dance.touched}</td><td class="num"><b>${pct(L.pooled.mod / L.pooled.ticks)}</b></td></tr>`;
  const cells = $("#lib-cells", el);
  const shareColor = (s) => (s === 0 ? "#1a1a1a" : s < 0.1 ? "#6b5a2c" : s < 0.3 ? "#b07a35" : s < 0.6 ? "#c96a45" : "#e8867a");
  for (const f of famOrder) {
    const row = document.createElement("div");
    row.style.cssText = "display:flex;align-items:center;gap:8px;margin:2px 0";
    row.innerHTML = `<span class="tiny" style="width:150px">${f}</span>`;
    const c = document.createElement("div");
    c.className = "cells";
    for (const r of L.rows.filter((x) => x.family === f).sort((a, b) => b.share - a.share)) {
      const s = document.createElement("span");
      s.style.background = shareColor(r.share);
      s.title = `${r.name}: ${pct(r.share)} of ticks changed`;
      s.onclick = () => open(r.name);
      c.appendChild(s);
    }
    row.appendChild(c);
    cells.appendChild(row);
  }
  const view = new RobotView($("#lib-view", el), ctx, { visual: false, camera: [470, -440, 320] });
  const ghost = view.addGhost(0xb49ad8, 0.28);
  let cur = null, chart;
  const frame = (k) => {
    const V = L.view[cur];
    view.setPose(V.O[k]);
    view.setPose(V.R[k], ghost);
    chart.cursor(k * V.dt);
    $("#lib-time", el).textContent = `t = ${fr(k * V.dt, 2)} s · requested ${fr(V.d_req[k])} mm · filtered ${fr(V.d_out[k])} mm`;
  };
  const pl = player(el, { range: $("#lib-t", el), playBtn: $("#lib-play", el), n: 2, onFrame: frame, fps: 25 });
  function open(name) {
    const V = L.view[name];
    const row = L.rows.find((r) => r.name === name);
    $$("#lib-table tr", el).forEach((tr) => tr.classList.toggle("sel", tr.dataset.name === name));
    if (!V) { $("#lib-overlay", el).innerHTML = `<b>${name}</b>: the filter does not change it (smallest requested gap ${fr(row.min_req)} mm)`; return; }
    cur = name;
    const ts = V.R.map((_, i) => i * V.dt);
    chart = lineChart($("#lib-chart", el), { w: 600, h: 150, pad: [22, 14, 22, 46], xlabel: "t [s]", ylabel: "gap [mm]", series: [{ x: ts, y: V.d_req, color: PURPLE, dash: "5 3" }, { x: ts, y: V.d_out, color: SAGE, width: 2 }], hlines: [{ y: 5, color: AMBER, label: "5 mm" }] });
    pl.set(V.R.length, 25);
    const k0 = V.d_req.indexOf(Math.min(...V.d_req));
    $("#lib-t", el).value = k0;
    frame(k0);
    $("#lib-overlay", el).innerHTML = `<b>${name}</b> (${row.family}) · ${row.mod} of ${row.n} ticks changed · largest deviation ${fr(row.dev_mm)} mm / ${fr(row.dev_deg)}°` +
      (name === "emo:fear1" ? "<br>fear1: the targets never go below 7.2 mm, so nothing changes. But on the robot, the measured pose came within 3.5 mm and touched." : "");
  }
  let sortKey = "share";
  const table = () => {
    const rows = [...L.rows].sort((a, b) => (sortKey === "min_req" ? a.min_req - b.min_req : b[sortKey] - a[sortKey]));
    $("#lib-table", el).innerHTML = `<tr><th>move</th><th>family</th><th class="num">ticks changed</th><th class="num">deviation</th><th class="num">smallest gap</th></tr>` +
      rows.map((r) => `<tr class="click" data-name="${r.name}"><td class="mono">${r.name.replace(/^(emo|dance|gesture):/, "")}</td><td class="tiny">${r.family.replace("gesture ", "g. ")}</td><td class="num">${pct(r.share, 0)}</td><td class="num">${fr(r.dev_mm)} mm / ${fr(r.dev_deg)}°</td><td class="num">${fr(r.min_req)} mm</td></tr>`).join("");
    $$("#lib-table tr.click", el).forEach((tr) => (tr.onclick = () => open(tr.dataset.name)));
  };
  radio($("#lib-sort", el), "sort", (k) => { sortKey = k; table(); });
  table();
  open("emo:dying1");
  window.__lib = { open };
  onSlideVisible(el, () => view.resize());
};

// ------------------------------------------------------------------ animation checker
INIT["Animation checker"] = (el) => {
  const CK = D.checker;
  const vA = new RobotView($("#ck-req", el), ctx, { visual: false, witness: false, camera: [430, -470, 320] });
  const vB = new RobotView($("#ck-out", el), ctx, { visual: false, witness: false, camera: [430, -470, 320] });
  vA.controls.addEventListener("change", () => { vB.camera.position.copy(vA.camera.position); vB.controls.target.copy(vA.controls.target); vB.controls.update(); });
  let n = Object.keys(CK)[0], chart;
  const frame = (k) => {
    const c = CK[n];
    vA.setPose(c.R[k]);
    vB.setPose(c.C[k]);
    chart.cursor(c.t[k]);
    $("#ck-time", el).textContent = `t = ${fr(c.t[k], 2)} s · as authored ${fr(c.d_req[k])} mm · corrected ${fr(c.d_corrected[k])} mm`;
  };
  const pl = player(el, { range: $("#ck-t", el), playBtn: $("#ck-play", el), n: 2, onFrame: frame, fps: 25 });
  const select = (name) => {
    n = name;
    const c = CK[n], s = c.stats;
    chart = lineChart($("#ck-chart", el), {
      w: 760, h: 140, pad: [20, 14, 22, 46], xlabel: "t [s]", ylabel: "gap [mm]", ylim: [Math.max(-40, Math.min(...c.d_req) - 2), Math.max(...c.d_req) + 2],
      series: [{ x: c.t, y: c.d_req, color: PURPLE, dash: "5 3" }, { x: c.t, y: c.d_filtered, color: "#666", width: 1.2 }, { x: c.t, y: c.d_corrected, color: SAGE, width: 2 }],
      hlines: [{ y: 5, color: AMBER, label: "5 mm" }],
    });
    for (const [a, b] of s.spans) svg("rect", { x: chart.X(a), width: Math.max(2, chart.X(b) - chart.X(a)), y: 20, height: 98, fill: "#c96a45", opacity: 0.22 }, chart.svg);
    $("#ck-stats", el).innerHTML = [
      ["risky ticks (target below 5 mm)", `${s.risky} of ${s.n}`],
      ["smallest gap as authored", `${fr(s.min_req)} mm`],
      ["smallest gap after the filter", `${fr(s.min_filtered, 2)} mm`],
      ["smallest gap after the correction", `${fr(s.min_corrected, 2)} mm (segments ${fr(s.min_seg_corrected, 2)})`],
      ["largest change to the move", `${fr(s.dev_mm)} mm / ${fr(s.dev_deg)}°`],
      ["peak acceleration: authored, filtered, corrected", `${fr(s.acc_req, 2)} / ${fr(s.acc_filtered, 2)} / ${fr(s.acc_corrected, 2)}`],
    ].map(([a, b]) => `<tr><td class="tiny">${a}</td><td class="num">${b}</td></tr>`).join("");
    $("#ck-spans", el).textContent = `Risky spans: ${s.spans.slice(0, 6).map(([a, b, m]) => `${fr(a, 2)} to ${fr(b, 2)} s (smallest gap ${fr(m)} mm)`).join("; ")}${s.spans.length > 6 ? `; and ${s.spans.length - 6} more` : ""}.`;
    const ex = $("#ck-export", el);
    ex.href = c.export;
    ex.setAttribute("download", c.export.split("/").pop());
    pl.set(c.t.length, 25);
    const k0 = c.d_req.indexOf(Math.min(...c.d_req));
    $("#ck-t", el).value = k0;
    frame(k0);
  };
  const b = $("#ck-moves", el);
  for (const m of Object.keys(CK)) button(b, m, m === n ? "on" : "", null, { ck: m });
  radio(b, "ck", select);
  select(n);
  onSlideVisible(el, () => { vA.resize(); vB.resize(); });
};

// ------------------------------------------------------------------ integration
INIT["Where to plug it"] = (el) => {
  $("#modes-table", el).innerHTML = PLAN.enforcement.map(([m, t]) => `<tr><td class="mono" style="color:#fff">${m}</td><td class="small">${t}</td></tr>`).join("");
};

// ------------------------------------------------------------------ plan
$$(".plan-version").forEach((e) => (e.textContent = "· " + PLAN.PLAN_VERSION));
INIT["Plan: goals"] = (el) => {
  $("#goals-table", el).innerHTML = `<tr><th>id</th><th>goal</th><th>done when</th></tr>` +
    PLAN.goals.map((g) => `<tr><td style="color:#fff">${g.id}</td><td style="width:230px">${g.goal}</td><td><ul style="margin:0;padding-left:16px">${g.done.map((d) => `<li style="font-size:11.5px;margin:0">${d}</li>`).join("")}</ul></td></tr>`).join("");
  $("#vq-table", el).innerHTML = `<tr><th>#</th><th>question</th><th>data</th><th>answers</th></tr>` +
    PLAN.validationQuestions.map((v, i) => `<tr><td>${i + 1}</td><td style="color:#fff">${v[0]}</td><td>${v[1]}</td><td>${v[2]}</td></tr>`).join("");
};
INIT["Plan: tickets"] = (el) => {
  const T = PLAN.tickets, byId = Object.fromEntries(T.map((t) => [t.id, t]));
  const cp = PLAN.criticalPath, par = PLAN.parallelOnPath || {};
  const onPath = new Set([...cp, ...Object.keys(par)]);
  const layer = {};
  const L = (id) => {
    if (id.startsWith("ext:")) return null;
    if (layer[id] !== undefined) return layer[id];
    const ds = byId[id].deps.filter((d) => !d.startsWith("ext:"));
    layer[id] = ds.length ? 1 + Math.max(...ds.map(L)) : 0;
    return layer[id];
  };
  T.forEach((t) => L(t.id));
  const dependants = (id, acc = new Set()) => { T.filter((t) => t.deps.includes(id)).forEach((t) => { if (!acc.has(t.id)) { acc.add(t.id); dependants(t.id, acc); } }); return acc; };
  for (let k = 1; k < cp.length; k++) if (layer[cp[k]] <= layer[cp[k - 1]]) {
    const shift = layer[cp[k - 1]] + 1 - layer[cp[k]];
    [cp[k], ...dependants(cp[k])].forEach((id) => (layer[id] += shift));
  }
  const nL = Math.max(...Object.values(layer)) + 1;
  const W = 1192, H = 470, nw = 92, nh = 44, gap = 72;
  const colX = (l) => 4 + l * ((W - nw - 8) / (nL - 1));
  const midY = 180;
  const pos = {};
  for (let l = 0; l < nL; l++) {
    const ids = T.filter((t) => layer[t.id] === l).map((t) => t.id);
    const main = ids.filter((i) => cp.includes(i));
    const paral = ids.filter((i) => par[i]);
    const others = ids.filter((i) => !onPath.has(i)).sort((a, b) => {
      const by = (id) => { const ys = byId[id].deps.filter((d) => pos[d]).map((d) => pos[d][1]); return ys.length ? ys.reduce((x, y) => x + y) / ys.length : midY; };
      return by(a) - by(b);
    });
    main.forEach((id) => (pos[id] = [colX(l), midY]));
    paral.forEach((id) => (pos[id] = [colX(l), midY + gap]));
    const slots = paral.length ? [-1, 2, -2, 3, -3] : [-1, 1, -2, 2, -3, 3];
    others.forEach((id, i) => (pos[id] = [colX(l), midY + slots[i] * gap]));
  }
  Object.keys(PLAN.external).forEach((e, i) => { const tgt = T.find((t) => t.deps.includes(e)); pos[e] = [colX(layer[tgt.id] - 1), midY + 3 * gap + i * 50]; });
  const s = svg("svg", { width: W, height: H }, $("#plan-graph", el));
  const defs = svg("defs", {}, s);
  for (const [id, col] of [["ga", "#5a5a5a"], ["gc", "#c96a45"]]) {
    const mk = svg("marker", { id, viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 6, markerHeight: 6, orient: "auto" }, defs);
    svg("path", { d: "M0,0L10,5L0,10z", fill: col }, mk);
  }
  const critEdge = (a, b) => {
    const i = cp.indexOf(a);
    if (i >= 0 && cp[i + 1] === b) return true;
    for (const [p, alongside] of Object.entries(par)) {
      const j = cp.indexOf(alongside);
      if (b === p && a === cp[j - 1]) return true;
      if (a === p && b === cp[j + 1]) return true;
    }
    return false;
  };
  const edge = (a, b, crit, dashed) => {
    const [x1, y1] = pos[a], [x2, y2] = pos[b];
    const sx = x1 + nw, sy = y1 + nh / 2, tx = x2, ty = y2 + nh / 2, mx = (sx + tx) / 2;
    svg("path", { d: `M${sx},${sy}C${mx},${sy} ${mx},${ty} ${tx - 2},${ty}`, fill: "none", stroke: crit ? "#c96a45" : "#3d3d3d", "stroke-width": crit ? 2.6 : 1.1, "stroke-dasharray": dashed ? "6 4" : "", "marker-end": `url(#${crit ? "gc" : "ga"})` }, s);
  };
  const edges = [];
  for (const t of T) for (const d of t.deps) edges.push([d, t.id]);
  edges.filter(([a, b]) => !critEdge(a, b)).forEach(([a, b]) => edge(a, b, false, a.startsWith("ext:")));
  edges.filter(([a, b]) => critEdge(a, b)).forEach(([a, b]) => edge(a, b, true, false));
  const tip = $("#tooltip");
  const wrap = (txt, n) => { const out = []; let line = ""; for (const w of txt.split(" ")) { if ((line + " " + w).trim().length > n) { out.push(line.trim()); line = w; } else line += " " + w; } out.push(line.trim()); return out; };
  for (const [id, [x, y]] of Object.entries(pos)) {
    const t = byId[id];
    const crit = onPath.has(id);
    const g = svg("g", {}, s);
    const stc = { done: "#7fb08a", partly: "#d9a441", open: "#8a8a8a", replaced: "#5a5a5a" }[t && t.status] || "#8a8a8a";
    svg("rect", { x, y, width: nw, height: nh, rx: 8, fill: t && t.session ? "#1b1208" : "#000", stroke: crit ? "#c96a45" : t && t.session ? "#d9a441" : "#4a4a4a", "stroke-width": crit ? 2.2 : 1.2, "stroke-dasharray": t && t.status !== "replaced" ? "" : "4 3", opacity: t && t.status === "replaced" ? 0.55 : 1 }, g);
    if (t && t.status) {
      const lab = { done: "✓ done", partly: "◐ partly", open: "○ open", replaced: "replaced" }[t.status];
      svg("text", { x: x + nw - 5, y: y + 15, "font-size": 8.6, "text-anchor": "end", fill: stc, "font-family": "JetBrains Mono, monospace" }, g).textContent = lab;
    }
    svg("text", { x: x + 7, y: y + 15, "font-size": 12.5, "font-weight": 800, fill: "#fff", "font-family": "Archivo" }, g).textContent = t ? id : "external";
    wrap(t ? t.title : PLAN.external[id], 16).slice(0, 2).forEach((l, i) => (svg("text", { x: x + 7, y: y + 28 + i * 11, "font-size": 9.6, fill: "#8a8a8a" }, g).textContent = l));
    if (t) {
      g.addEventListener("mousemove", (e) => {
        tip.style.display = "block";
        tip.innerHTML = `<b>${id}: ${t.title}</b><br>${t.text || ""}<br><span style="color:#8a8a8a">depends on: ${t.deps.map((d) => PLAN.external[d] || d).join(", ") || "nothing"}</span>`;
        tip.style.left = e.clientX + 14 + "px"; tip.style.top = e.clientY + 10 + "px";
      });
      g.addEventListener("mouseleave", () => (tip.style.display = "none"));
    }
  }
  $("#plan-cp", el).innerHTML = `Critical path: ${cp.slice(0, cp.indexOf("S3")).join(" → ")} → (S3 and E1 in parallel) → ${cp.slice(cp.indexOf("S4")).join(" → ")}. The four robot sessions set the schedule, not the computing work.`;
};
INIT["Plan: sessions and safety"] = (el) => {
  $("#sessions-table", el).innerHTML = `<tr><th>session</th><th>content (robot and operator)</th><th>needs</th></tr>` +
    PLAN.sessions.map((x) => `<tr><td style="color:#fff">${x.id}</td><td>${x.what}</td><td class="mono" style="font-size:11.5px">${x.needs}</td></tr>`).join("");
  $("#safety-list", el).innerHTML = PLAN.safetyRules.map((r) => `<li>${r}</li>`).join("");
};

// ------------------------------------------------------------------ bench
INIT["Cost and native path"] = (el) => {
  const M = D.bench.mac.results, R = D.bench.robot.results, PE = D.bench.plane_eval_mac_us;
  const us = (v) => (v >= 1000 ? `${fr(v / 1000, 2)} ms` : `${fr(v, v < 10 ? 1 : 0)} µs`);
  const rows = [
    ["Placo IK + self-collision", "a  Placo IK + self-collision constraint"],
    ["Placo IK + collision + compute_collision", "a+ Placo IK+collision + compute_collision(5mm)"],
    ["Rust analytical IK (cost paid today)", "b  AnalyticalKinematics.ik (Rust, daemon default)"],
    ["exact coal distance, Placo shapes", "x  exact coal distance, simple model", "≈0.27 ms (×13)"],
    ["exact coal distance, coarse meshes", "x  exact coal distance, mesh model", "≈0.40 ms (×13)"],
    ["clearance table (6D), multilinear (pure Python)", "c  table 6D x,y,z,r,p,yaw linear: check"],
    ["clearance table (6D), nearest cell", "c  table 6D x,y,z,r,p,yaw cellmin: check"],
    ["clearance table without x, y (4D)", "c  table 4D z,r,p,yaw 5mm/5deg linear: check"],
    ["table projection, 8 bisections (unsafe ticks)", "c  table 6D x,y,z,r,p,yaw project only (unsafe inputs)"],
    ["capsule + 893 spheres (numpy)", "d  proxy capsule vs 893 spheres (numpy)"],
    ["MLP 4-64-64-1 (cost only)", "e  MLP 4-64-64-1 forward (numpy, cost only)"],
    ["plane: lowest of 32 vertices", "pe:plane-32", "~60 µs"],
    ["GJK, full head vs 7 pieces", "pe:gjk-70", "~180 µs"],
  ];
  $("#bench-table", el).innerHTML = `<tr><th>candidate</th><th class="num">Mac p50</th><th class="num">Mac p99</th><th class="num">robot p50</th><th class="num">robot p99</th><th class="num">share of a 20 ms tick</th></tr>` +
    rows.map(([lab, key, est]) => {
      const m = key.startsWith("pe:") ? { median_us: PE[key.slice(3)][0], p99_us: PE[key.slice(3)][1] } : M[key];
      const r = R[key];
      const rob = r ? `<td class="num">${us(r.median_us)}</td><td class="num">${us(r.p99_us)}</td><td class="num">${fr((100 * r.median_us) / 20000, 1)} %</td>`
        : `<td class="num est">${est} <span class="tag est">estimate</span></td><td class="num">–</td><td class="num">–</td>`;
      return `<tr${key === "pe:gjk-70" ? ' class="chosen"' : ""}><td>${lab}</td><td class="num">${us(m.median_us)}</td><td class="num">${us(m.p99_us)}</td>${rob}</tr>`;
    }).join("");
};

INIT["Later: two rates"] = (el) => {
  const s = svg("svg", { width: 1192, height: 170 }, $("#tworate-diagram", el));
  const defs = svg("defs", {}, s);
  const mk = svg("marker", { id: "arr2", viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: "auto" }, defs);
  svg("path", { d: "M0,0L10,5L0,10z", fill: "#8a8a8a" }, mk);
  const box = (x, y, w, h, t, lines, col) => {
    svg("rect", { x, y, width: w, height: h, rx: 12, fill: "#000", stroke: col, "stroke-width": 1.8 }, s);
    svg("text", { x: x + 14, y: y + 24, "font-size": 14, "font-weight": 800, fill: "#fff", "font-family": "Archivo" }, s).textContent = t;
    lines.forEach((l, i) => (svg("text", { x: x + 14, y: y + 44 + i * 16, "font-size": 12, fill: "#c9c9c9" }, s).textContent = l));
  };
  box(10, 10, 560, 112, "Motion and safety tier (50 Hz or less)", ["makes the final pose: moves, tracking, wobble", "checks it against the head/shell envelope, projects if necessary", "runs IK and publishes validated targets with timestamps"], SAGE);
  box(660, 10, 520, 112, "Low-level tier (approximately 100 Hz)", ["only interpolates between validated targets", "writes the motors", "in the daemon or in the Rust motor controller"], AMBER);
  svg("path", { d: "M572,66L656,66", stroke: "#8a8a8a", "stroke-width": 1.8, "marker-end": "url(#arr2)" }, s);
  svg("text", { x: 614, y: 57, "text-anchor": "middle", "font-size": 11, fill: "#8a8a8a" }, s).textContent = "targets";
  svg("text", { x: 10, y: 150, "font-size": 12.5, fill: "#8a8a8a" }, s).textContent = "The safety check gets a larger budget per validated pose. The motors still get a smooth command at a high rate.";
};

// ------------------------------------------------------------------ start
const start = parseInt(location.hash.slice(1), 10);
show(Number.isFinite(start) ? start - 1 : 0);
window.__ready = true;
