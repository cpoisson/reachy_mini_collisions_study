// Minimal SVG / canvas charts (no dependency).
const NS = "http://www.w3.org/2000/svg";

export function fr(x, n = 1) {
  if (x === null || x === undefined || Number.isNaN(x)) return "–";
  let s = Number(x).toFixed(n);
  if (/^-0(\.0*)?$/.test(s)) s = s.slice(1);
  return s.replace("-", "−");
}

export function svg(tag, attrs = {}, parent) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}

function ticks(lo, hi, n = 5) {
  const span = hi - lo;
  const step0 = span / n;
  const mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0) || step0;
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}

// series: [{x:[], y:[], color, width, dash, label}], hlines: [{y, color, label, dash}]
export function lineChart(el, { series, hlines = [], xlabel = "", ylabel = "", w = 560, h = 220, ylim, xlim, pad = [36, 14, 30, 46] }) {
  el.innerHTML = "";
  const s = svg("svg", { width: w, height: h, viewBox: `0 0 ${w} ${h}` }, el);
  const [pt, pr, pb, pl] = pad;
  const xs = series.flatMap((d) => d.x), ys = series.flatMap((d) => d.y).filter((v) => v !== null && isFinite(v));
  const x0 = xlim ? xlim[0] : Math.min(...xs), x1 = xlim ? xlim[1] : Math.max(...xs);
  let y0 = ylim ? ylim[0] : Math.min(...ys, ...hlines.map((l) => l.y)), y1 = ylim ? ylim[1] : Math.max(...ys, ...hlines.map((l) => l.y));
  if (!ylim) { const m = (y1 - y0) * 0.06 || 1; y0 -= m; y1 += m; }
  const X = (v) => pl + ((v - x0) / (x1 - x0 || 1)) * (w - pl - pr);
  const Y = (v) => pt + (1 - (v - y0) / (y1 - y0 || 1)) * (h - pt - pb);
  for (const t of ticks(y0, y1, 5)) {
    svg("line", { x1: pl, x2: w - pr, y1: Y(t), y2: Y(t), stroke: "#222" }, s);
    svg("text", { x: pl - 5, y: Y(t) + 3.5, "text-anchor": "end" }, s).textContent = fr(t, Number.isInteger(t) ? 0 : 1);
  }
  for (const t of ticks(x0, x1, 6)) svg("text", { x: X(t), y: h - pb + 14, "text-anchor": "middle" }, s).textContent = fr(t, Number.isInteger(t) ? 0 : 1);
  svg("line", { x1: pl, x2: w - pr, y1: h - pb, y2: h - pb, stroke: "#4a4a4a" }, s);
  svg("line", { x1: pl, x2: pl, y1: pt, y2: h - pb, stroke: "#4a4a4a" }, s);
  if (y0 < 0 && y1 > 0) svg("line", { x1: pl, x2: w - pr, y1: Y(0), y2: Y(0), stroke: "#5a5a5a", "stroke-width": 1 }, s);
  for (const l of hlines) {
    svg("line", { x1: pl, x2: w - pr, y1: Y(l.y), y2: Y(l.y), stroke: l.color || "#d98a1f", "stroke-dasharray": l.dash || "5 4", "stroke-width": 1.3 }, s);
    if (l.label) svg("text", { x: w - pr - 2, y: Y(l.y) - 4, "text-anchor": "end", fill: l.color || "#d98a1f" }, s).textContent = l.label;
  }
  for (const d of series) {
    let p = "";
    d.x.forEach((xv, i) => {
      const yv = d.y[i];
      if (yv === null || !isFinite(yv)) return;
      p += `${p ? "L" : "M"}${X(xv).toFixed(1)},${Y(Math.max(y0, Math.min(y1, yv))).toFixed(1)}`;
    });
    svg("path", { d: p, fill: "none", stroke: d.color, "stroke-width": d.width || 1.8, "stroke-dasharray": d.dash || "" }, s);
  }
  svg("text", { x: pl, y: pt - 8 }, s).textContent = ylabel;
  svg("text", { x: w - pr, y: h - 2, "text-anchor": "end" }, s).textContent = xlabel;
  const cur = svg("line", { y1: pt, y2: h - pb, stroke: "#fff", "stroke-width": 1, visibility: "hidden" }, s);
  return {
    svg: s, X, Y,
    cursor(x) { cur.setAttribute("x1", X(x)); cur.setAttribute("x2", X(x)); cur.setAttribute("visibility", "visible"); },
  };
}

// bars: [{label, value, color}], hlines as in lineChart
export function barChart(el, { bars, hlines = [], w = 520, h = 300, ylabel = "", ylim }) {
  el.innerHTML = "";
  const s = svg("svg", { width: w, height: h }, el);
  const pt = 24, pb = 62, pl = 40, pr = 10;
  const vals = bars.map((b) => b.value);
  const y0 = ylim ? ylim[0] : Math.min(0, ...vals) - 1, y1 = ylim ? ylim[1] : Math.max(...vals, ...hlines.map((l) => l.y)) + 1;
  const Y = (v) => pt + (1 - (v - y0) / (y1 - y0)) * (h - pt - pb);
  const bw = (w - pl - pr) / bars.length;
  for (const t of ticks(y0, y1, 6)) {
    svg("line", { x1: pl, x2: w - pr, y1: Y(t), y2: Y(t), stroke: "#222" }, s);
    svg("text", { x: pl - 5, y: Y(t) + 3.5, "text-anchor": "end" }, s).textContent = fr(t, 0);
  }
  bars.forEach((b, i) => {
    const x = pl + i * bw + bw * 0.15;
    svg("rect", { x, width: bw * 0.7, y: Math.min(Y(b.value), Y(0)), height: Math.abs(Y(b.value) - Y(0)), fill: b.color, rx: 2 }, s);
    svg("text", { x: x + bw * 0.35, y: b.value >= 0 ? Y(b.value) - 3 : Y(b.value) + 11, "text-anchor": "middle", style: "font-size:10px" }, s).textContent = fr(b.value, 1);
    const t = svg("text", { x: x + bw * 0.35, y: h - pb + 10, "text-anchor": "end", transform: `rotate(-45 ${x + bw * 0.35} ${h - pb + 10})` }, s);
    t.textContent = b.label;
  });
  svg("line", { x1: pl, x2: w - pr, y1: Y(0), y2: Y(0), stroke: "#5a5a5a" }, s);
  for (const l of hlines) {
    svg("line", { x1: pl, x2: w - pr, y1: Y(l.y), y2: Y(l.y), stroke: l.color, "stroke-dasharray": "5 4", "stroke-width": 1.3 }, s);
    svg("text", { x: pl + 4, y: Y(l.y) - 4, "text-anchor": "start", fill: l.color }, s).textContent = l.label;
  }
  svg("text", { x: pl, y: 12 }, s).textContent = ylabel;
  return s;
}

// points: [{x, y, color, label, hollow}]
export function scatter(el, { points, w = 420, h = 340, xlim, ylim, xlabel, ylabel, diagonal = false, box = null, extra }) {
  el.innerHTML = "";
  const s = svg("svg", { width: w, height: h }, el);
  const pt = 18, pb = 34, pl = 40, pr = 12;
  const X = (v) => pl + ((v - xlim[0]) / (xlim[1] - xlim[0])) * (w - pl - pr);
  const Y = (v) => pt + (1 - (v - ylim[0]) / (ylim[1] - ylim[0])) * (h - pt - pb);
  for (const t of ticks(...xlim, 6)) { svg("line", { x1: X(t), x2: X(t), y1: pt, y2: h - pb, stroke: "#1c1c1c" }, s); svg("text", { x: X(t), y: h - pb + 14, "text-anchor": "middle" }, s).textContent = fr(t, 0); }
  for (const t of ticks(...ylim, 6)) { svg("line", { x1: pl, x2: w - pr, y1: Y(t), y2: Y(t), stroke: "#1c1c1c" }, s); svg("text", { x: pl - 5, y: Y(t) + 3.5, "text-anchor": "end" }, s).textContent = fr(t, 0); }
  if (diagonal) {
    const a = Math.max(xlim[0], ylim[0]), b = Math.min(xlim[1], ylim[1]);
    svg("path", { d: `M${X(a)},${Y(a)}L${X(b)},${Y(b)}L${X(b)},${Y(ylim[1])}L${X(a)},${Y(ylim[1])}Z`, fill: "#2a140c", stroke: "none" }, s);
    svg("line", { x1: X(a), y1: Y(a), x2: X(b), y2: Y(b), stroke: "#c96a45", "stroke-dasharray": "5 4" }, s);
  }
  if (box) svg("rect", { x: X(box[0]), y: Y(box[3]), width: X(box[1]) - X(box[0]), height: Y(box[2]) - Y(box[3]), fill: "none", stroke: "#6ea37c", "stroke-width": 1.6, "stroke-dasharray": "6 4" }, s);
  if (extra) extra(s, X, Y);
  for (const p of points) {
    svg("circle", { cx: X(p.x), cy: Y(p.y), r: 5, fill: p.hollow ? "#000" : p.color, stroke: p.color, "stroke-width": 2 }, s);
    if (p.label) svg("text", { x: X(p.x) + (p.dx ?? 7), y: Y(p.y) + (p.dy ?? 4), style: "font-size:11px;fill:#ddd", "text-anchor": p.anchor || "start" }, s).textContent = p.label;
  }
  svg("text", { x: w - pr, y: h - 3, "text-anchor": "end" }, s).textContent = xlabel;
  svg("text", { x: pl, y: 11 }, s).textContent = ylabel;
  return { svg: s, X, Y };
}

// marching squares on a grid Z[i][j] (rows = y), returns segments in grid coordinates
export function contour(Z, level) {
  const segs = [];
  const ny = Z.length, nx = Z[0].length;
  const interp = (a, b) => (level - a) / (b - a);
  for (let i = 0; i < ny - 1; i++)
    for (let j = 0; j < nx - 1; j++) {
      const v = [Z[i][j], Z[i][j + 1], Z[i + 1][j + 1], Z[i + 1][j]];
      const pts = [];
      const corners = [[j, i], [j + 1, i], [j + 1, i + 1], [j, i + 1]];
      for (let k = 0; k < 4; k++) {
        const a = v[k], b = v[(k + 1) % 4];
        if ((a < level) !== (b < level)) {
          const t = interp(a, b);
          const [x0, y0] = corners[k], [x1, y1] = corners[(k + 1) % 4];
          pts.push([x0 + t * (x1 - x0), y0 + t * (y1 - y0)]);
        }
      }
      if (pts.length === 2) segs.push(pts);
      else if (pts.length === 4) segs.push([pts[0], pts[1]], [pts[2], pts[3]]);
    }
  return segs;
}

export function divergingColor(d, M) {
  // dark theme: terracotta below 0, amber up to the margin, then green fading to near black
  const lerp = (a, b, t) => a.map((x, i) => Math.round(x + (b[i] - x) * Math.max(0, Math.min(1, t))));
  if (d < 0) return lerp([150, 70, 45], [90, 35, 22], -d / 15);
  if (d < M) return lerp([175, 120, 40], [120, 90, 35], d / M);
  return lerp([40, 80, 52], [14, 22, 16], (d - M) / 25);
}

// heat map with contours; grid: {xs, ys, Z (rows over ys)}, contours: [{Z, level, color, width, dash}]
export function heatmap(el, { xs, ys, Z, M, contours = [], w = 460, h = 400, xlabel, ylabel, overlay }) {
  el.innerHTML = "";
  const pl = 44, pb = 34, pt = 24, pr = 10;
  const s = svg("svg", { width: w, height: h }, el);
  const X = (v) => pl + ((v - xs[0]) / (xs[xs.length - 1] - xs[0])) * (w - pl - pr);
  const Y = (v) => pt + (1 - (v - ys[0]) / (ys[ys.length - 1] - ys[0])) * (h - pt - pb);
  const cw = (w - pl - pr) / (xs.length - 1), ch = (h - pt - pb) / (ys.length - 1);
  const cv = document.createElement("canvas");
  cv.width = xs.length; cv.height = ys.length;
  const cx = cv.getContext("2d");
  const img = cx.createImageData(xs.length, ys.length);
  for (let i = 0; i < ys.length; i++)
    for (let j = 0; j < xs.length; j++) {
      const c = divergingColor(Z[i][j], M);
      const k = ((ys.length - 1 - i) * xs.length + j) * 4;
      img.data.set([...c, 255], k);
    }
  cx.putImageData(img, 0, 0);
  svg("image", { href: cv.toDataURL(), x: pl - cw / 2, y: pt - ch / 2, width: w - pl - pr + cw, height: h - pt - pb + ch, preserveAspectRatio: "none", style: "image-rendering:pixelated" }, s);
  for (const c of contours) {
    let d = "";
    for (const [[a, b], [e, f]] of contour(c.Z, c.level)) d += `M${(pl + a * cw).toFixed(1)},${Y(ys[0] + b * (ys[1] - ys[0])).toFixed(1)}L${(pl + e * cw).toFixed(1)},${Y(ys[0] + f * (ys[1] - ys[0])).toFixed(1)}`;
    svg("path", { d, stroke: c.color, "stroke-width": c.width || 2, fill: "none", "stroke-dasharray": c.dash || "", "stroke-linecap": "round" }, s);
  }
  for (const t of ticks(xs[0], xs[xs.length - 1], 8)) svg("text", { x: X(t), y: h - pb + 14, "text-anchor": "middle" }, s).textContent = fr(t, 0);
  for (const t of ticks(ys[0], ys[ys.length - 1], 8)) svg("text", { x: pl - 5, y: Y(t) + 3.5, "text-anchor": "end" }, s).textContent = fr(t, 0);
  svg("text", { x: w - pr, y: h - 3, "text-anchor": "end" }, s).textContent = xlabel;
  svg("text", { x: pl - 30, y: 12, "text-anchor": "start" }, s).textContent = ylabel;
  if (overlay) overlay(s, X, Y);
  return { svg: s, X, Y };
}
