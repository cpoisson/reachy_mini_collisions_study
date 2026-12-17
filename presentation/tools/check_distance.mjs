// Compare the JS signed distance (assets/js/geom.js) with the coal values exported by build_assets.py.
// Usage: node presentation/tools/check_distance.mjs
import { readFileSync } from "node:fs";
import { HeadShellModel } from "../assets/js/geom.js";
const base = new URL("../assets/data/", import.meta.url);
const geo = JSON.parse(readFileSync(new URL("geometry.json", base)));
const val = JSON.parse(readFileSync(new URL("validation.json", base)));
const m = new HeadShellModel(geo);
let worst = 0, worstName = "", nPen = 0, wPen = 0, wit = 0;
const t0 = performance.now();
for (const r of val) {
  const c = m.clearance(r.q);
  const e = Math.abs(c.d - r.d);
  if (r.d < 0) { nPen++; wPen = Math.max(wPen, e); }
  else if (r.d > 0.5) wit = Math.max(wit, Math.hypot(...c.pA.map((v, i) => v - r.p1[i])), Math.hypot(...c.pB.map((v, i) => v - r.p2[i])));
  if (e > worst) { worst = e; worstName = `${r.name} js ${c.d.toFixed(3)} coal ${r.d.toFixed(3)}`; }
}
const ms = (performance.now() - t0) / val.length;
console.log(`${val.length} poses (${nPen} penetrating): max |js - coal| = ${worst.toFixed(4)} mm (${worstName}); penetrating max ${wPen.toFixed(4)} mm; witness max dev (separated) ${wit.toFixed(3)} mm; ${ms.toFixed(2)} ms/pose`);
process.exit(worst <= 0.5 ? 0 : 1);
