import { defaultParams, sweepOnce, refineBand } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  drawForceVectors,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-obstacle-repulsion");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 45;

  const N = 9;
  const startX = 60;
  const endX = 540;
  const y = 180;
  let band = Array.from({ length: N }, (_, i) => ({
    x: startX + ((endX - startX) * i) / (N - 1),
    y,
    expansion: params.maxExpansion,
  }));

  const obstacle = { x: 300, y: 180, r: 28 };
  let lastDetails = null;

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawObstacles(ctx, [obstacle], colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: false });
    drawForceVectors(ctx, band, lastDetails, colors, 16);
  }

  function tick() {
    const refined = refineBand(band, [obstacle], params);
    const result = sweepOnce(refined.band, [obstacle], params);
    band = result.band;
    lastDetails = result.details;
    render();
  }

  makeDraggable(canvas, [obstacle], { radius: obstacle.r, onDrag: () => {} });

  const gainSlider = document.getElementById("pg-or-gain");
  if (gainSlider) bindSlider(gainSlider, (v) => (params.externalForceGain = v));

  setInterval(tick, 100);
  render();
  watchTheme(render);
}
