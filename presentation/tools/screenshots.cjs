// Headless check: every slide renders without console errors; saves screenshots.
// Needs playwright (npm i playwright) and Google Chrome; serve the folder first:
//   python3 -m http.server -d presentation 8000
//   NODE_PATH=/path/to/node_modules node presentation/tools/screenshots.cjs [http://localhost:8000]
const { chromium } = require("playwright");
const path = require("path");
const fs = require("fs");
(async () => {
  const url = process.argv[2] || "http://localhost:8000/";
  const out = path.join(__dirname, "..", "screenshots");
  fs.mkdirSync(out, { recursive: true });
  const browser = await chromium.launch({ channel: "chrome", args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"] });
  const page = await browser.newPage({ viewport: { width: 1280, height: 720 }, deviceScaleFactor: 1.5 });
  const errors = [];
  page.on("console", (m) => { if (m.type() === "error") errors.push(`[${m.type()}] ${m.text()}`); });
  page.on("pageerror", (e) => errors.push(`[pageerror] ${e.message}`));
  page.on("response", (r) => { if (r.status() >= 400) errors.push(`[http ${r.status()}] ${r.url()}`); });
  page.on("requestfailed", (r) => errors.push(`[requestfailed] ${r.url()}`));
  await page.goto(url, { waitUntil: "networkidle" });
  await page.waitForFunction(() => window.__ready === true, null, { timeout: 30000 });
  const titles = await page.$$eval(".slide", (s) => s.map((x) => x.dataset.title));
  const report = [];
  for (let i = 0; i < titles.length; i++) {
    const before = errors.length;
    await page.evaluate((k) => window.__show(k), i);
    await page.waitForTimeout(i === 4 ? 2500 : 1200);
    const info = await page.evaluate(() => {
      const s = document.querySelector(".slide.active");
      const r = s.getBoundingClientRect();
      const overflow = [...s.querySelectorAll("*")].some((e) => { const b = e.getBoundingClientRect(); return b.width && (b.bottom > r.bottom + 1 || b.right > r.right + 1); });
      return { canvases: s.querySelectorAll("canvas").length, svgs: s.querySelectorAll("svg").length, overflow };
    });
    if (titles[i] === "Sandbox") {
      // play a recorded target run that goes deep into the shell and check the per-piece highlight
      await page.evaluate(() => window.__sandbox.play("t:dying1"));
      await page.waitForTimeout(2500);
      info.sandboxPlay = await page.evaluate(() => {
        const v = window.__sandbox.view;
        const hl = v.pieces.filter((m) => m.material.color.getHex() !== m.userData.base).length;
        return { frame: window.__sandbox.frame, highlightedPieces: hl };
      });
    }
    const f = path.join(out, `${String(i + 1).padStart(2, "0")}.png`);
    await page.screenshot({ path: f });
    report.push({ slide: i + 1, title: titles[i], ...info, newErrors: errors.slice(before) });
  }
  const check = await page.evaluate(() => window.__distanceCheck || null);
  console.log(JSON.stringify({ slides: titles.length, distanceCheck: check, report, errors }, null, 1));
  await browser.close();
  process.exit(errors.length ? 1 : 0);
})();
