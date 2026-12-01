// BEV 캔버스 좌표 검사: 오버레이(P)와 배경 BEV 영상(0~3 m × ±0.6 m, 120×300)이 같은 축척·위치여야 한다.
//   node src/auto_control/test/web/bev_geometry.test.js   (playwright 필요)
const { chromium } = require("playwright");
const http = require("http");
const fs = require("fs");
const path = require("path");
const root = path.resolve(__dirname, "../../web");
const types = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json", ".jpg": "image/jpeg" };
const server = http.createServer((req, res) => {
  const f = path.join(root, decodeURIComponent(req.url.split("?")[0]));
  fs.readFile(f, (e, d) => { if (e) { res.writeHead(404); res.end(); } else { res.writeHead(200, { "Content-Type": types[path.extname(f)] || "application/octet-stream" }); res.end(d); } });
});
server.listen(0, async () => {
  const b = await chromium.launch();
  const p = await b.newPage();
  await p.goto(`http://localhost:${server.address().port}/index.html?demo&still&bev=1`);
  await p.waitForTimeout(500);
  const g = await p.evaluate(() => {
    const cv = document.getElementById("bev");
    return { w: cv.width, h: cv.height, cssW: cv.getBoundingClientRect().width, cssH: cv.getBoundingClientRect().height,
             far: P(3.0, 0.6), near: P(0.0, -0.6), rect: bevImageRect(), scale };
  });
  const lane = await p.evaluate(() => {
    document.getElementById("togBev").checked = false;
    const left = [[0.6, 0.3], [2.2, 0.1]];
    const right = [[0.8, -0.3]];
    const gap = [1.4, 0.2];
    const pixel = (point) => {
      const [u, v] = P(...point);
      return Array.from(ctx.getImageData(u, v, 1, 1).data);
    };
    drawBev(null);
    const gapBefore = pixel(gap);
    drawBev({ lane: { left, right, path: [] }, memory: [], detections: [], vehicle: {} });
    return { left: left.map(pixel), right: pixel(right[0]), gapBefore, gapAfter: pixel(gap) };
  });
  const exitStatus = await p.evaluate(() => {
    renderTunnel({ enabled: true, state: "OUTSIDE", source: "IR" }, null, false);
    return document.getElementById("tcnLane").textContent;
  });
  const longRange = await p.evaluate(async () => {
    const point = [3.295, 0.775];  // 180×350 영상의 열 12, 행 20 중심
    const frame = { ...latest, bev: { x_max_m: 3.5, y_half_m: 0.9 },
      lane: { left: [], right: [], path: [] }, memory: [], detections: [], plan: null };
    const raw = document.createElement("canvas");
    raw.width = 180; raw.height = 350;
    const rawCtx = raw.getContext("2d");
    rawCtx.fillStyle = "#202020"; rawCtx.fillRect(0, 0, raw.width, raw.height);
    rawCtx.fillStyle = "#20e020"; rawCtx.fillRect(11, 19, 3, 3);
    const img = document.getElementById("bevImg");
    document.getElementById("togBev").checked = true;
    img.src = raw.toDataURL();
    await img.decode();
    const labels = {};
    const fillText = ctx.fillText;
    ctx.fillText = function (text, u, v) { labels[text] = [u, v]; fillText.call(this, text, u, v); };
    drawBev(frame);
    ctx.fillText = fillText;
    const [u, v] = P(...point);
    const sample = () => Array.from(ctx.getImageData(Math.round(u), Math.round(v), 1, 1).data);
    const rgbPixel = sample();
    frame.lane.left = [point];
    drawBev(frame);
    const overlayPixel = sample();
    const rect = bevImageRect();
    const { width: cssW, height: cssH } = cv.getBoundingClientRect();
    const expanded = { w: cv.width, h: cv.height, cssW, cssH, rect, labels, u, v, rgbPixel, overlayPixel,
      heading: document.getElementById("bevRange").textContent };
    drawBev(latest);
    return { ...expanded, fallbackWidth: cv.width };
  });
  await b.close();
  server.close();
  const fails = [];
  const near = (a, e) => Math.abs(a - e) < 1e-6;
  // 오버레이 축척으로 본 영상 영역 = 배경을 그리는 영역
  if (!(near(g.rect.x, g.far[0]) && near(g.rect.y, g.far[1]) && near(g.rect.w, g.near[0] - g.far[0]) && near(g.rect.h, g.near[1] - g.far[1])))
    fails.push(`image rect ${JSON.stringify(g.rect)} != overlay box ${JSON.stringify([g.far, g.near])}`);
  // 영상 1 px = 1 cm 이 가로·세로 같은 축척 (120:300)
  if (!near(g.rect.w / 120, g.rect.h / 300)) fails.push(`image aspect stretched: ${g.rect.w}x${g.rect.h}`);
  // 캔버스가 표시 범위를 다 담고 CSS로 늘어나지 않음
  if (!near(g.cssW, g.w) || !near(g.cssH, g.h)) fails.push(`canvas css ${g.cssW}x${g.cssH} != ${g.w}x${g.h}`);
  if (g.near[1] > g.h) fails.push(`x=0 at ${g.near[1]}px is below canvas height ${g.h}`);
  if (!lane.left.every(([r, , b]) => b > r + 50)) fails.push("left boundary points were not drawn");
  if (lane.right[0] <= lane.right[2] + 50) fails.push("single right boundary point was not drawn");
  if (!lane.gapBefore.every((channel, i) => channel === lane.gapAfter[i]))
    fails.push("the renderer drew between unconnected left boundary points");
  if (!exitStatus.includes("차선 선택 RGB") || !exitStatus.includes("첫 RGB 결과 수신 대기"))
    fails.push("the selected source did not update before the first RGB result");
  if (longRange.w !== 360 || longRange.h !== 824 || !near(longRange.rect.w, 360) || !near(longRange.rect.h, 700) ||
      Math.abs(longRange.cssH - longRange.cssW * longRange.h / longRange.w) > 1 || longRange.fallbackWidth !== 240 ||
      !longRange.heading.includes("0~3.5 m · ±0.9 m"))
    fails.push(`incorrect long-range canvas or geometry ${JSON.stringify(longRange)}`);
  if (!near(longRange.u, 25) || !near(longRange.v, 41) || longRange.rgbPixel[1] < 180 ||
      longRange.overlayPixel[2] < longRange.overlayPixel[0] + 100)
    fails.push("long-range image and lane point do not align");
  const labels = longRange.labels;
  if (!labels["3.5 m"] || !labels["+0.75 m"] || !labels["0.00 m"] || !labels["-0.75 m"] ||
      !near(labels["+0.75 m"][0], 30) || !near(labels["0.00 m"][0], 180) || !near(labels["-0.75 m"][0], 330))
    fails.push("long-range metric axes are missing or misplaced");
  console.log(fails.length ? "FAIL\n" + fails.join("\n") : "PASS", JSON.stringify(g));
  process.exit(fails.length ? 1 : 0);
});
