import { defaultParams, buildBand, refineBand, sweepOnce } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  drawDot,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-goal-near-obstacle");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 45;

  const robot = { x: 70, y: 180 };
  const goal = { x: 530, y: 180 };
  const obstacles = [
    { x: 260, y: 150, r: 30 },
    { x: 380, y: 210, r: 30 },
  ];

  let band = [];
  let broken = false;

  function rebuildFromEndpoints() {
    const N = 9;
    const waypoints = Array.from({ length: N }, (_, i) => ({
      x: robot.x + ((goal.x - robot.x) * i) / (N - 1),
      y: robot.y + ((goal.y - robot.y) * i) / (N - 1),
    }));
    const built = buildBand(waypoints, obstacles, params);
    if (built) {
      band = built;
      broken = false;
    } else {
      band = waypoints.map((w) => ({ ...w, expansion: 0 }));
      broken = true;
    }
  }

  const status = document.getElementById("pg-gno-status");

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawObstacles(ctx, obstacles, colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: false });
    drawDot(ctx, robot, 7, colors.robot, "robot", colors);
    drawDot(ctx, goal, 7, colors.goal, "goal", colors);
    if (status) {
      status.innerHTML = broken
        ? `<strong style="color:${colors.broken}">Broken - robot or goal too close to an obstacle, or the gap between obstacles is too tight.</strong>`
        : `<strong style="color:${colors.robot}">Band valid.</strong>`;
    }
  }

  function tick() {
    if (broken) {
      rebuildFromEndpoints();
      render();
      return;
    }
    const refined = refineBand(band, obstacles, params);
    broken = refined.broken;
    if (!broken) {
      const result = sweepOnce(refined.band, obstacles, params);
      band = result.band;
    } else {
      band = refined.band;
    }
    render();
  }

  makeDraggable(canvas, [robot, goal, ...obstacles], {
    radius: 8,
    onDrag: (pt) => {
      if (pt === robot || pt === goal) rebuildFromEndpoints();
      render();
    },
  });

  const externalSlider = document.getElementById("pg-gno-external");
  if (externalSlider) bindSlider(externalSlider, (v) => (params.externalForceGain = v));
  const internalSlider = document.getElementById("pg-gno-internal");
  if (internalSlider) bindSlider(internalSlider, (v) => (params.internalForceGain = v));

  rebuildFromEndpoints();
  setInterval(tick, 120);
  render();
  watchTheme(render);
}
