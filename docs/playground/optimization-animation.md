# Playground: Optimization Animation

This demo runs the full [optimization loop](../algorithm/optimization-loop.md) - refine, sweep forward, sweep backward, repeat - and lets you **play, pause, and scrub** through the resulting iterations, exactly the way `EBandPlanner::optimizeBand()` runs a fixed number of sweeps per control cycle (`num_iterations_eband_optimization`).

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-optimization-animation" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-oa-scrub">Iteration</label>
<input type="range" id="pg-oa-scrub" min="0" max="8" step="1" value="0">
<span class="slider-value" data-value-for="pg-oa-scrub">0</span>
</div>
<div class="playground-buttons">
<button id="pg-oa-play" type="button">Play</button>
<button id="pg-oa-reset" type="button">Reset</button>
</div>
<p class="playground-readout" id="pg-oa-status">Iteration 0 (initial band, before optimization)</p>
<p class="playground-hint">Drag the obstacle before pressing Reset to try a different scene.</p>
</div>
</div>

## What to notice

- **Iteration 0** is the raw band converted directly from the initial (kinked) path - before any force has been applied at all.
- Watch individual bubbles jump early on, then settle into much smaller adjustments in later iterations - this is the per-bubble [equilibrium approximation](../algorithm/optimization-loop.md#when-a-step-overshoots-the-equilibrium-approximation) doing its bisection search whenever a step overshoots.
- If the scene reaches a stable shape before the scrubber's last position, later iterations will look nearly identical to each other - in the real planner, this is exactly why 3 iterations is usually "enough": most of the change happens in the first sweep or two.
- Drag the obstacle to overlap the initial straight-ish path heavily, then Reset - with a large enough obstacle relative to the gap available, watch the band declare itself **broken** partway through the iterations, instead of converging. This is the live version of [Common Failure Cases - Band snapping](../failure-cases.md#band-snapping-band-breaking).
