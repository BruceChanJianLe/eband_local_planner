import { distanceField, defaultParams } from "./eband-engine.js";
import {
  setupCanvas,
  clear,
  themeColors,
  drawGrid,
  drawObstacles,
  makeDraggable,
  bindSlider,
  watchTheme,
} from "./canvas-utils.js";

const canvas = document.getElementById("pg-bubble-radius");
if (canvas) {
  const ctx = setupCanvas(canvas);
  const readout = document.getElementById("pg-br-readout");
  const params = defaultParams();

  const obstacle = { x: 220, y: 180, r: 40 };
  const bubble = { x: 420, y: 180 };

  function render() {
    const colors = themeColors();
    clear(ctx, canvas, colors);
    drawGrid(ctx, canvas, colors);

    // influence-region boundary
    ctx.beginPath();
    ctx.setLineDash([5, 5]);
    ctx.arc(obstacle.x, obstacle.y, obstacle.r + params.maxExpansion, 0, Math.PI * 2);
    ctx.strokeStyle = colors.grid;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.setLineDash([]);

    drawObstacles(ctx, [obstacle], colors);

    const expansion = distanceField(bubble.x, bubble.y, [obstacle], params);
    ctx.beginPath();
    ctx.arc(bubble.x, bubble.y, expansion, 0, Math.PI * 2);
    ctx.fillStyle = colors.bubble;
    ctx.fill();
    ctx.strokeStyle = colors.bubbleStroke;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(bubble.x, bubble.y, 4, 0, Math.PI * 2);
    ctx.fillStyle = colors.band;
    ctx.fill();

    if (readout) readout.textContent = expansion.toFixed(1);
  }

  makeDraggable(canvas, [bubble], { radius: 6, onDrag: render });

  const inflationSlider = document.getElementById("pg-br-inflation");
  if (inflationSlider) {
    bindSlider(inflationSlider, (v) => {
      params.maxExpansion = v;
      render();
    });
  } else {
    render();
  }

  watchTheme(render);
}
