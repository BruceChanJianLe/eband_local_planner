import { defaultParams, buildBand, refineBand, sweepOnce } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  drawForceVectors,
  drawDot,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-full-simulator");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 45;

  const robot = { x: 80, y: 210 };
  const goal = { x: 660, y: 210 };
  const obstacles = [
    { x: 260, y: 170, r: 34 },
    { x: 420, y: 250, r: 34 },
    { x: 540, y: 150, r: 26 },
  ];

  let globalPath = [];
  let band = [];
  let lastDetails = null;
  let broken = false;

  function rebuildFromEndpoints() {
    const N = 11;
    globalPath = Array.from({ length: N }, (_, i) => ({
      x: robot.x + ((goal.x - robot.x) * i) / (N - 1),
      y: robot.y + ((goal.y - robot.y) * i) / (N - 1),
    }));
    const built = buildBand(globalPath, obstacles, params);
    if (built) {
      band = built;
      broken = false;
    } else {
      band = globalPath.map((w) => ({ ...w, expansion: 0 }));
      broken = true;
    }
  }

  const status = document.getElementById("pg-fs-status");

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);

    // dashed original global path
    ctx.beginPath();
    ctx.setLineDash([6, 6]);
    globalPath.forEach((p, i) => (i === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
    ctx.strokeStyle = colors.grid;
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.setLineDash([]);

    drawObstacles(ctx, obstacles, colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: true });
    drawForceVectors(ctx, band, lastDetails, colors, 14);
    drawDot(ctx, robot, 7, colors.robot, "robot", colors);
    drawDot(ctx, goal, 7, colors.goal, "goal", colors);

    if (status) {
      status.innerHTML = broken
        ? `<strong style="color:${colors.broken}">Band broken.</strong>`
        : `<strong style="color:${colors.robot}">Band valid - path length ${pathLen(band).toFixed(0)} (dashed original: ${pathLen(globalPath).toFixed(0)}).</strong>`;
    }
  }

  function pathLen(pts) {
    let len = 0;
    for (let i = 1; i < pts.length; i++) len += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    return len;
  }

  function tick() {
    if (broken) {
      rebuildFromEndpoints();
      render();
      return;
    }
    // Runs `numIterations` refine+sweep passes per tick, the same way
    // EBandPlanner::optimizeBand() runs num_iterations_eband_optimization
    // sweeps per control cycle - so the iterations slider is visible as
    // "how far the band gets per tick," not just a cosmetic knob.
    let current = band;
    let brokenNow = false;
    let details = lastDetails;
    for (let i = 0; i < params.numIterations; i++) {
      const refined = refineBand(current, obstacles, params);
      if (refined.broken) {
        brokenNow = true;
        current = refined.band;
        break;
      }
      const result = sweepOnce(refined.band, obstacles, params);
      current = result.band;
      details = result.details;
    }
    band = current;
    broken = brokenNow;
    lastDetails = details;
    render();
  }

  makeDraggable(canvas, [robot, goal, ...obstacles], {
    radius: 8,
    onDrag: (pt) => {
      if (pt === robot || pt === goal) rebuildFromEndpoints();
      render();
    },
  });

  const bindings = [
    ["pg-fs-internal", (v) => (params.internalForceGain = v), (v) => v.toFixed(1)],
    ["pg-fs-external", (v) => (params.externalForceGain = v), (v) => v.toFixed(1)],
    ["pg-fs-overlap", (v) => (params.minRelativeOverlap = v), (v) => v.toFixed(2)],
    ["pg-fs-iterations", (v) => (params.numIterations = v), (v) => String(v)],
    ["pg-fs-tiny", (v) => (params.tinyBubbleExpansion = v), (v) => v.toFixed(1)],
    ["pg-fs-recursion", (v) => (params.maxRecursionDepth = v), (v) => String(v)],
    ["pg-fs-overshoot", (v) => (params.equilibriumRelativeOvershoot = v), (v) => v.toFixed(2)],
    ["pg-fs-significant", (v) => (params.significantForce = v), (v) => v.toFixed(2)],
    [
      "pg-fs-maxexp",
      (v) => {
        params.maxExpansion = v;
        rebuildFromEndpoints();
      },
      (v) => String(v),
    ],
  ];
  for (const [id, setter, format] of bindings) {
    const el = document.getElementById(id);
    if (el) bindSlider(el, setter, format);
  }

  rebuildFromEndpoints();
  setInterval(tick, 120);
  render();
  watchTheme(render);
}
