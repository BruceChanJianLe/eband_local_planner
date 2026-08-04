import { defaultParams, sweepOnce, internalForce } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawBandPath,
  drawBubbles,
  drawArrow,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-internal-force");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 24; // keeps the adaptive step size sane with no obstacles around

  const N = 7;
  const startX = 80;
  const endX = 520;
  const y = 180;
  // `band` objects are mutated in place (never reassigned) so the drag
  // handles below keep referring to the live bubbles across resets/sweeps.
  const band = Array.from({ length: N }, (_, i) => ({
    x: startX + ((endX - startX) * i) / (N - 1),
    y,
    expansion: params.maxExpansion,
  }));

  function setBandTo(positions) {
    positions.forEach((p, i) => {
      band[i].x = p.x;
      band[i].y = p.y;
      band[i].expansion = p.expansion;
    });
  }

  let running = false;
  let timer = null;

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: false });
    for (let i = 1; i < band.length - 1; i++) {
      const f = internalForce(i, band, params);
      drawArrow(ctx, band[i], { x: band[i].x + f.x * 18, y: band[i].y + f.y * 18 }, colors.internalForce, 2);
    }
  }

  function pluck() {
    stop();
    setBandTo(
      Array.from({ length: N }, (_, i) => ({
        x: startX + ((endX - startX) * i) / (N - 1),
        y,
        expansion: params.maxExpansion,
      }))
    );
    const mid = Math.floor(N / 2);
    band[mid].y += 110;
    if (band[mid - 1]) band[mid - 1].y += 40;
    if (band[mid + 1]) band[mid + 1].y += 40;
    render();
  }

  function step() {
    const result = sweepOnce(band, [], params);
    setBandTo(result.band);
    render();
    const totalForce = result.details.reduce((sum, d) => (d ? sum + Math.hypot(d.internal.x, d.internal.y) : sum), 0);
    if (totalForce < 0.01) stop();
  }

  function start() {
    if (running) return;
    running = true;
    timer = setInterval(step, 180);
  }

  function stop() {
    running = false;
    if (timer) clearInterval(timer);
    timer = null;
  }

  makeDraggable(canvas, band.slice(1, -1), {
    radius: 6,
    onDrag: () => {
      stop();
      render();
    },
  });

  const gainSlider = document.getElementById("pg-if-gain");
  if (gainSlider) bindSlider(gainSlider, (v) => (params.internalForceGain = v));

  const playBtn = document.getElementById("pg-if-play");
  if (playBtn) playBtn.addEventListener("click", start);
  const pluckBtn = document.getElementById("pg-if-pluck");
  if (pluckBtn) pluckBtn.addEventListener("click", pluck);

  pluck();
  watchTheme(render);
}
