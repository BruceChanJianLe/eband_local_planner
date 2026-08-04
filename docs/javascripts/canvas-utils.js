// canvas-utils.js
//
// Shared drawing + interaction helpers for the playground demos. Nothing
// here is eband-specific math (that's eband-engine.js) - just canvas
// plumbing so every demo looks and behaves consistently.

export function setupCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  canvas.width = rect.width * dpr;
  canvas.height = rect.height * dpr;
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  return ctx;
}

export function clear(ctx, canvas, colors) {
  const rect = canvas.getBoundingClientRect();
  ctx.clearRect(0, 0, rect.width, rect.height);
  ctx.fillStyle = colors.background;
  ctx.fillRect(0, 0, rect.width, rect.height);
}

export function themeColors() {
  const dark =
    document.body.getAttribute("data-md-color-scheme") === "slate" ||
    window.matchMedia("(prefers-color-scheme: dark)").matches;
  return dark
    ? {
        background: "#161b22",
        grid: "#262c36",
        obstacle: "#c25b5b",
        obstacleFill: "rgba(194,91,91,0.35)",
        band: "#7aa2f7",
        bubble: "rgba(122,162,247,0.18)",
        bubbleStroke: "rgba(122,162,247,0.55)",
        robot: "#9ece6a",
        goal: "#e0af68",
        internalForce: "#7aa2f7",
        externalForce: "#c25b5b",
        totalForce: "#9ece6a",
        text: "#c9d1d9",
        broken: "#e0af68",
      }
    : {
        background: "#ffffff",
        grid: "#eceff4",
        obstacle: "#b0413e",
        obstacleFill: "rgba(176,65,62,0.25)",
        band: "#3f51b5",
        bubble: "rgba(63,81,181,0.10)",
        bubbleStroke: "rgba(63,81,181,0.45)",
        robot: "#2e7d32",
        goal: "#b8860b",
        internalForce: "#3f51b5",
        externalForce: "#b0413e",
        totalForce: "#2e7d32",
        text: "#37474f",
        broken: "#b8860b",
      };
}

export function drawGrid(ctx, canvas, colors, step = 20) {
  const rect = canvas.getBoundingClientRect();
  ctx.strokeStyle = colors.grid;
  ctx.lineWidth = 1;
  for (let x = 0; x <= rect.width; x += step) {
    ctx.beginPath();
    ctx.moveTo(x + 0.5, 0);
    ctx.lineTo(x + 0.5, rect.height);
    ctx.stroke();
  }
  for (let y = 0; y <= rect.height; y += step) {
    ctx.beginPath();
    ctx.moveTo(0, y + 0.5);
    ctx.lineTo(rect.width, y + 0.5);
    ctx.stroke();
  }
}

export function drawObstacles(ctx, obstacles, colors) {
  for (const o of obstacles) {
    ctx.beginPath();
    if (o.r !== undefined) {
      ctx.arc(o.x, o.y, o.r, 0, Math.PI * 2);
    } else {
      ctx.rect(o.x - o.hw, o.y - o.hh, o.hw * 2, o.hh * 2);
    }
    ctx.fillStyle = colors.obstacleFill;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = colors.obstacle;
    ctx.stroke();
  }
}

export function drawBubbles(ctx, band, colors, { showRadius = true } = {}) {
  if (showRadius) {
    for (const b of band) {
      ctx.beginPath();
      ctx.arc(b.x, b.y, b.expansion, 0, Math.PI * 2);
      ctx.fillStyle = colors.bubble;
      ctx.fill();
      ctx.strokeStyle = colors.bubbleStroke;
      ctx.lineWidth = 1;
      ctx.stroke();
    }
  }
  for (const b of band) {
    ctx.beginPath();
    ctx.arc(b.x, b.y, 3, 0, Math.PI * 2);
    ctx.fillStyle = colors.band;
    ctx.fill();
  }
}

export function drawBandPath(ctx, band, colors) {
  if (band.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(band[0].x, band[0].y);
  for (let i = 1; i < band.length; i++) ctx.lineTo(band[i].x, band[i].y);
  ctx.strokeStyle = colors.band;
  ctx.lineWidth = 2.5;
  ctx.stroke();
}

export function drawArrow(ctx, from, to, color, width = 2) {
  const dx = to.x - from.x;
  const dy = to.y - from.y;
  const len = Math.sqrt(dx * dx + dy * dy);
  if (len < 0.5) return;
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(from.x, from.y);
  ctx.lineTo(to.x, to.y);
  ctx.stroke();
  const angle = Math.atan2(dy, dx);
  const headLen = Math.min(8, len * 0.4);
  ctx.beginPath();
  ctx.moveTo(to.x, to.y);
  ctx.lineTo(to.x - headLen * Math.cos(angle - Math.PI / 6), to.y - headLen * Math.sin(angle - Math.PI / 6));
  ctx.lineTo(to.x - headLen * Math.cos(angle + Math.PI / 6), to.y - headLen * Math.sin(angle + Math.PI / 6));
  ctx.closePath();
  ctx.fill();
}

export function drawForceVectors(ctx, band, details, colors, scale = 12) {
  if (!details) return;
  for (let i = 0; i < band.length; i++) {
    const d = details[i];
    if (!d) continue;
    const b = band[i];
    drawArrow(ctx, b, { x: b.x + d.internal.x * scale, y: b.y + d.internal.y * scale }, colors.internalForce, 1.5);
    drawArrow(ctx, b, { x: b.x + d.external.x * scale, y: b.y + d.external.y * scale }, colors.externalForce, 1.5);
  }
}

export function drawDot(ctx, pos, radius, fill, label, colors) {
  ctx.beginPath();
  ctx.arc(pos.x, pos.y, radius, 0, Math.PI * 2);
  ctx.fillStyle = fill;
  ctx.fill();
  if (label) {
    ctx.fillStyle = colors.text;
    ctx.font = "11px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText(label, pos.x, pos.y - radius - 6);
  }
}

// Simple drag-and-drop for a list of {x,y,...} handles on a canvas.
export function makeDraggable(canvas, points, { radius = 10, onDrag } = {}) {
  let dragging = null;

  function toLocal(evt) {
    const rect = canvas.getBoundingClientRect();
    return { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
  }

  canvas.addEventListener("pointerdown", (evt) => {
    const p = toLocal(evt);
    for (const pt of points) {
      const dx = p.x - pt.x;
      const dy = p.y - pt.y;
      if (Math.sqrt(dx * dx + dy * dy) <= (pt.r || radius) + 4) {
        dragging = pt;
        canvas.setPointerCapture(evt.pointerId);
        break;
      }
    }
  });
  canvas.addEventListener("pointermove", (evt) => {
    if (!dragging) return;
    const p = toLocal(evt);
    dragging.x = p.x;
    dragging.y = p.y;
    if (onDrag) onDrag(dragging);
  });
  canvas.addEventListener("pointerup", () => {
    dragging = null;
  });
  canvas.addEventListener("pointercancel", () => {
    dragging = null;
  });
}

// Wires a <input type="range"> to a callback and its adjacent value label
// (expects a sibling element with data-value-for="<slider id>").
export function bindSlider(slider, onChange, format = (v) => v) {
  const label = document.querySelector(`[data-value-for="${slider.id}"]`);
  const update = () => {
    const v = parseFloat(slider.value);
    if (label) label.textContent = format(v);
    onChange(v);
  };
  slider.addEventListener("input", update);
  update();
}

export function watchTheme(callback) {
  const observer = new MutationObserver(callback);
  observer.observe(document.body, { attributes: true, attributeFilter: ["data-md-color-scheme"] });
  return observer;
}
