// three.js view of the head and the shell, in the SDK world frame (z up, mm).
// Every view colours the head by clearance and each shell piece by its own distance to the head:
// light red when the piece overlaps the head, orange when it is inside the margin.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import { flat, rotZ } from "./geom.js";

const PIECE_BASE = [0x5b6673, 0x66717e, 0x717c88, 0x6a6577, 0x756f82, 0x7f798c, 0x625e70];
const C_SAGE = 0x6ea37c, C_AMBER = 0xd9a441, C_TERRA = 0xc96a45, C_RED = 0xe8867a;
const stlCache = new Map();

export function clearanceColor(d, M) {
  const red = new THREE.Color(C_TERRA), amber = new THREE.Color(C_AMBER), sage = new THREE.Color(C_SAGE);
  if (d < 0) return red;
  if (d < M) return red.clone().lerp(amber, d / M);
  return amber.clone().lerp(sage, Math.min(1, (d - M) / Math.max(M, 1)));
}

export function m4(T) { // row-major 16 -> THREE.Matrix4
  const m = new THREE.Matrix4();
  m.set(...T);
  return m;
}

export function hullGeometry(h) {
  const pos = [];
  for (const [a, b, c] of h.f) for (const i of [a, b, c]) pos.push(...h.v[i]);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  g.computeVertexNormals();
  return g;
}

function edgesOf(h, color, opacity = 1) {
  const pos = [];
  for (const [i, j] of h.e) pos.push(...h.v[i], ...h.v[j]);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity }));
}

export function loadSTL(url) {
  if (!stlCache.has(url)) stlCache.set(url, new Promise((res, rej) => new STLLoader().load(url, res, undefined, rej)));
  return stlCache.get(url);
}

export class RobotView {
  constructor(el, ctx, opts = {}) {
    this.el = el;
    this.ctx = ctx;
    this.model = ctx.model;
    this.geo = ctx.geo;
    this.opts = Object.assign({ visual: true, full: false, collision: true, margin: 5, clearance: true, witness: true, headOpacity: 0.55, camera: null }, opts);
    this.margin = this.opts.margin;
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true }));
    el.appendChild(r.domElement);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(32, 1, 5, 5000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(...(this.opts.camera || [520, -400, 400]));
    this.controls = new OrbitControls(this.camera, r.domElement);
    this.controls.target.set(0, 0, this.opts.targetZ ?? 165);
    this.controls.addEventListener("change", () => this.render());
    this.controls.update();
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x303030, 1.7));
    const dl = new THREE.DirectionalLight(0xffffff, 1.5);
    dl.position.set(300, -200, 600);
    this.scene.add(dl);
    const grid = new THREE.GridHelper(400, 20, 0x2a2a2a, 0x1a1a1a);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);

    this.T_bd0 = m4(flat(this.geo.T_bd0_inv)).invert();
    this.body = new THREE.Group();
    this.body.matrixAutoUpdate = false;
    this.scene.add(this.body);
    this.world = new THREE.Group();
    this.scene.add(this.world);

    // shell: 7 convex collision pieces (body_down frame)
    this.pieces = this.geo.shell.map((s, i) => {
      const mesh = new THREE.Mesh(hullGeometry(s), new THREE.MeshStandardMaterial({ color: PIECE_BASE[i], flatShading: true, roughness: 0.85, transparent: true, opacity: 0.9 }));
      const edges = edgesOf(s, 0x9aa3ad, 0.25);
      mesh.add(edges);
      mesh.userData = { base: PIECE_BASE[i], edges };
      this.body.add(mesh);
      return mesh;
    });
    this.collisionGroup = new THREE.Group();
    this.pieces.forEach((p) => this.collisionGroup.add(p));
    this.body.add(this.collisionGroup);
    this.collisionGroup.visible = this.opts.collision;
    this.inflated = new THREE.Group();
    for (const s of this.geo.shell) {
      const m = new THREE.Mesh(hullGeometry(s.inflated5), new THREE.MeshStandardMaterial({ color: C_AMBER, transparent: true, opacity: 0.16, depthWrite: false, flatShading: true }));
      this.inflated.add(m);
    }
    this.inflated.visible = !!this.opts.inflated;
    this.body.add(this.inflated);

    this.head = this.makeHead(C_SAGE, this.opts.headOpacity);
    this.head.hull.visible = this.opts.collision;
    this.body.add(this.head.group);

    // witness line
    const lg = new THREE.BufferGeometry();
    lg.setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0, 0, 0, 0], 3));
    this.wline = new THREE.Line(lg, new THREE.LineBasicMaterial({ color: 0xffffff, depthTest: false }));
    this.wline.renderOrder = 10;
    const sg = new THREE.SphereGeometry(1.8, 12, 8);
    this.wA = new THREE.Mesh(sg, new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false }));
    this.wB = new THREE.Mesh(sg, new THREE.MeshBasicMaterial({ color: C_RED, depthTest: false }));
    this.wA.renderOrder = this.wB.renderOrder = 11;
    this.witness = new THREE.Group();
    this.witness.add(this.wline, this.wA, this.wB);
    this.witness.visible = this.opts.witness && this.opts.collision;
    this.body.add(this.witness);

    this.visualBody = new THREE.Group();
    this.body.add(this.visualBody);
    if (this.opts.visual) this.visualsReady = this.loadVisuals(this.opts.full ? this.geo.visuals_full : this.geo.visuals, this.opts.full);
    this.setBodyYaw(0);
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(el);
    this.resize();
  }

  makeHead(color, opacity) {
    const group = new THREE.Group();
    group.matrixAutoUpdate = false;
    const mat = new THREE.MeshStandardMaterial({ color, transparent: true, opacity, flatShading: true, roughness: 0.6, depthWrite: opacity > 0.5 });
    const hull = new THREE.Group();
    const mesh = new THREE.Mesh(hullGeometry(this.geo.head), mat);
    hull.add(mesh);
    hull.add(edgesOf(this.geo.head, 0xdddddd, 0.18));
    group.add(hull);
    const visual = new THREE.Group();
    group.add(visual);
    return { group, mat, mesh, hull, visual };
  }

  addGhost(color = 0xb49ad8, opacity = 0.28) {
    const h = this.makeHead(color, opacity);
    this.body.add(h.group);
    this.render();
    return h;
  }

  async loadVisuals(list, full) {
    const op = full ? 1 : 0.22;
    const matBody = new THREE.MeshStandardMaterial({ color: full ? 0xe9e6e0 : 0xd8d4cc, roughness: 0.65, transparent: !full, opacity: op, depthWrite: full });
    const matDark = new THREE.MeshStandardMaterial({ color: 0x3a3a3a, roughness: 0.5 });
    await Promise.all(list.map(async (v) => {
      try {
        const g = await loadSTL(v.file);
        const dark = full && /lens|arducam|m12|case|horn|led|bts2|b3b|phs|speaker|bearing|ball|antenna\.stl/.test(v.file);
        const mesh = new THREE.Mesh(g, dark ? matDark : matBody);
        mesh.matrixAutoUpdate = false;
        mesh.matrix.copy(m4(flat(v.T))).multiply(new THREE.Matrix4().makeScale(...v.scale));
        (v.frame === "head" ? this.head.visual : v.frame === "world" ? this.world : this.visualBody).add(mesh);
      } catch (e) {
        console.warn("visual mesh not loaded", v.file);
      }
    }));
    this.render();
  }

  setVisual(on) { this.visualBody.visible = on; this.head.visual.visible = on; this.world.visible = on; this.render(); }
  setInflated(on) { this.inflated.visible = on; this.render(); }
  setWitness(on) { this.witness.visible = on; this.render(); }

  setBodyYaw(deg) {
    this.bodyYaw = deg;
    this.body.matrix.copy(m4(rotZ(deg)).multiply(this.T_bd0));
    this.body.matrixWorldNeedsUpdate = true;
  }

  // per-piece highlight: light red = overlapping, orange = inside the margin
  highlight(per) {
    this.pieces.forEach((m, i) => {
      const d = per ? per[i] : Infinity;
      const mat = m.material, e = m.userData.edges.material;
      if (d < 0) { mat.color.setHex(C_RED); mat.emissive.setHex(0x5a1a12); e.color.setHex(0xffb4a8); e.opacity = 1; }
      else if (d < this.margin) { mat.color.setHex(0xe0b060); mat.emissive.setHex(0x3a2800); e.color.setHex(0xffd28a); e.opacity = 0.9; }
      else { mat.color.setHex(m.userData.base); mat.emissive.setHex(0x000000); e.color.setHex(0x9aa3ad); e.opacity = 0.25; }
    });
  }

  // q: head pose relative to the rotating body (mm/deg); returns the clearance result
  setPose(q, head = this.head, { color = true } = {}) {
    const X = this.model.headInBody(q);
    head.group.matrix.copy(m4(X));
    head.group.matrixWorldNeedsUpdate = true;
    let res = null;
    if (this.opts.clearance && head === this.head) {
      res = this.model.clearance(q, { all: true });
      if (color) head.mat.color.copy(clearanceColor(res.d, this.margin));
      const p = this.wline.geometry.attributes.position;
      p.setXYZ(0, ...res.pA);
      p.setXYZ(1, ...res.pB);
      p.needsUpdate = true;
      this.wA.position.set(...res.pA);
      this.wB.position.set(...res.pB);
      this.highlight(res.per);
    }
    this.render();
    return res;
  }

  colorHead(head, d) { head.mat.color.copy(clearanceColor(d, this.margin)); this.render(); }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    const scale = window.__stageScale || 1;
    this.renderer.setPixelRatio(Math.min(2.5, (window.devicePixelRatio || 1) * scale));
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.render();
  }

  render() {
    if (this._raf) return;
    this._raf = requestAnimationFrame(() => {
      this._raf = 0;
      this.renderer.render(this.scene, this.camera);
    });
  }
}

export { THREE };
