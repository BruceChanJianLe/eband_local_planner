import { defaultParams, refineBand, sweepOnce } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  drawBandPath,
  drawBubbles,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-narrow-corridor");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const params = defaultParams();
  params.maxExpansion = 40;

  const centerY = 180;
  let corridorWidth = 90;
  const wallThickness = 400;

  function walls() {
    const halfGap = corridorWidth / 2;
    return [
      { x: 300, y: centerY - halfGap - wallThickness / 2, hw: 260, hh: wallThickness / 2 },
      { x: 300, y: centerY + halfGap + wallThickness / 2, hw: 260, hh: wallThickness / 2 },
    ];
  }

  const waypoints = [
    { x: 40, y: centerY },
    { x: 160, y: centerY },
    { x: 300, y: centerY },
    { x: 440, y: centerY },
    { x: 560, y: centerY },
  ];

  let band = waypoints.map((w) => ({ ...w, expansion: params.maxExpansion }));
  let broken = false;

  function resetBand() {
    band = waypoints.map((w) => ({ ...w, expansion: params.maxExpansion }));
  }

  const status = document.getElementById("pg-nc-status");

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);
    drawObstacles(ctx, walls(), colors);
    drawBandPath(ctx, band, colors);
    drawBubbles(ctx, band, colors, { showRadius: false });
    if (status) {
      status.innerHTML = broken
        ? `<strong style="color:${colors.broken}">Broken - the band cannot maintain a valid overlapping chain through this corridor.</strong>`
        : `<strong style="color:${colors.robot}">Passable - the band maintains a connected, obstacle-clear chain.</strong>`;
    }
  }

  function tick() {
    const w = walls();
    const refined = refineBand(band, w, params);
    broken = refined.broken;
    if (!broken) {
      const result = sweepOnce(refined.band, w, params);
      band = result.band;
    } else {
      band = refined.band;
    }
    render();
  }

  const widthSlider = document.getElementById("pg-nc-width");
  if (widthSlider)
    bindSlider(widthSlider, (v) => {
      corridorWidth = v;
      resetBand();
    });
  const gainSlider = document.getElementById("pg-nc-obstacle-gain");
  if (gainSlider) bindSlider(gainSlider, (v) => (params.externalForceGain = v));
  const overlapSlider = document.getElementById("pg-nc-overlap");
  if (overlapSlider)
    bindSlider(overlapSlider, (v) => (params.minRelativeOverlap = v), (v) => v.toFixed(2));
  const bubbleSlider = document.getElementById("pg-nc-bubble");
  if (bubbleSlider)
    bindSlider(bubbleSlider, (v) => {
      params.maxExpansion = v;
      resetBand();
    });

  setInterval(tick, 120);
  render();
  watchTheme(render);
}
