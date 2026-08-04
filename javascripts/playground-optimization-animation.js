import { defaultParams, buildBand, optimize } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  makeDraggable,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-optimization-animation");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 40;
  const ITERATIONS = 8;

  const obstacle = { x: 300, y: 140, r: 34 };
  const waypoints = [
    { x: 60, y: 260 },
    { x: 180, y: 200 },
    { x: 300, y: 180 },
    { x: 420, y: 200 },
    { x: 540, y: 260 },
  ];

  let history = [];
  let index = 0;
  let playing = false;
  let timer = null;

  const scrub = document.getElementById("pg-oa-scrub");
  const status = document.getElementById("pg-oa-status");
  const playBtn = document.getElementById("pg-oa-play");

  function recompute() {
    stop();
    const band = buildBand(waypoints, [obstacle], params) || waypoints.map((w) => ({ ...w, expansion: 1 }));
    history = optimize(band, [obstacle], params, ITERATIONS);
    if (scrub) scrub.max = String(history.length - 1);
    index = 0;
    render();
  }

  function render() {
    const frame = history[index] || history[history.length - 1];
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawObstacles(ctx, [obstacle], colors);
    if (frame) {
      drawBandPath(ctx, frame.band, colors);
      drawBubbles(ctx, frame.band, colors, { showRadius: false });
    }
    if (scrub) {
      scrub.value = String(index);
      const label = document.querySelector(`[data-value-for="${scrub.id}"]`);
      if (label) label.textContent = String(index);
    }
    if (status) {
      if (frame && frame.broken) {
        status.textContent = `Iteration ${index}: band broken - a gap could not be closed`;
      } else if (index === history.length - 1) {
        status.textContent = `Iteration ${index}: converged`;
      } else if (index === 0) {
        status.textContent = "Iteration 0 (initial band, before optimization)";
      } else {
        status.textContent = `Iteration ${index}`;
      }
    }
  }

  function play() {
    if (playing) {
      stop();
      return;
    }
    playing = true;
    if (playBtn) playBtn.textContent = "Pause";
    timer = setInterval(() => {
      index += 1;
      if (index >= history.length) {
        index = history.length - 1;
        stop();
      }
      render();
    }, 500);
  }

  function stop() {
    playing = false;
    if (playBtn) playBtn.textContent = "Play";
    if (timer) clearInterval(timer);
    timer = null;
  }

  if (scrub) {
    scrub.addEventListener("input", () => {
      stop();
      index = parseInt(scrub.value, 10);
      render();
    });
  }
  if (playBtn) playBtn.addEventListener("click", play);
  const resetBtn = document.getElementById("pg-oa-reset");
  if (resetBtn) resetBtn.addEventListener("click", recompute);

  makeDraggable(canvas, [obstacle], { radius: obstacle.r, onDrag: render });

  recompute();
  watchTheme(render);
}
