import { defaultParams, sweepOnce, refineBand } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-elastic-constant");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 40;
  params.externalForceGain = 2.0;

  const N = 9;
  const startX = 60;
  const endX = 540;
  const y = 180;
  let band = Array.from({ length: N }, (_, i) => ({
    x: startX + ((endX - startX) * i) / (N - 1),
    y,
    expansion: params.maxExpansion,
  }));

  const obstacle = { x: 300, y: 155, r: 30 };
  let broken = false;

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawObstacles(ctx, [obstacle], colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: false });

    if (broken) {
      ctx.fillStyle = themeColors().broken;
      ctx.font = "bold 14px sans-serif";
      ctx.textAlign = "left";
      ctx.fillText("Band broken - gap could not be closed", 16, 24);
    }
  }

  function tick() {
    const refined = refineBand(band, [obstacle], params);
    broken = refined.broken;
    const result = sweepOnce(refined.band, [obstacle], params);
    band = result.band;
    render();
  }

  makeDraggable(canvas, [obstacle], { radius: obstacle.r, onDrag: () => {} });

  const gainSlider = document.getElementById("pg-ec-gain");
  const setGain = (v) => {
    params.internalForceGain = v;
    if (gainSlider) {
      gainSlider.value = v;
      const label = document.querySelector(`[data-value-for="${gainSlider.id}"]`);
      if (label) label.textContent = v.toFixed(2);
    }
  };
  if (gainSlider) bindSlider(gainSlider, setGain);

  const lowBtn = document.getElementById("pg-ec-low");
  if (lowBtn) lowBtn.addEventListener("click", () => setGain(0.25));
  const medBtn = document.getElementById("pg-ec-med");
  if (medBtn) medBtn.addEventListener("click", () => setGain(1.0));
  const highBtn = document.getElementById("pg-ec-high");
  if (highBtn) highBtn.addEventListener("click", () => setGain(3.0));

  setInterval(tick, 100);
  render();
  watchTheme(render);
}
