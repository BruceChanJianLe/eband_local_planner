# Playground: Obstacle Repulsion

This band is continuously re-optimizing itself, live, exactly the way the real planner re-optimizes every control cycle. **Drag the obstacle** into or near the band and watch it push the path away in real time - this is `calcExternalForces()` at work (see [Internal & External Forces](../algorithm/forces.md#external-force-stay-away-from-obstacles) and [Mathematical Explanation](../mathematics.md#external-force)).

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-obstacle-repulsion" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-or-gain">eband_external_force_gain</label>
<input type="range" id="pg-or-gain" min="0.2" max="6" step="0.1" value="2.0">
<span class="slider-value" data-value-for="pg-or-gain">2.0</span>
</div>
<p class="playground-hint">Drag the red obstacle anywhere; the band re-optimizes continuously.</p>
</div>
</div>

## What to notice

- With a low gain, the band barely reacts - it will cut close to, or even through, the obstacle before the internal (tension) force dominates.
- With a high gain, the band bows well clear of the obstacle from a distance - but push it too high (try the top of the slider) and watch how the band can overshoot to the *far* side of a corridor if you also drag a second constraint nearby (there's only one obstacle here, but the [Narrow Corridor Demo](narrow-corridor.md) shows this exact overshoot between two walls).
- Notice the repulsion effect **fades to nothing** once the obstacle is far enough from the band - this is the finite-difference gradient saturating once both of the bubble's sampled edges see the same, far-from-anything distance. This is exactly why the external force is described as "vanishing once comfortably far from any obstacle" in [The Elastic Band Algorithm](../algorithm/index.md#3-two-forces-pulling-in-opposite-directions).
- The push is strongest right at the *edge* of the obstacle and falls off smoothly moving away - until the edge of the influence region, where it drops to exactly zero without a smooth transition. This matches the known discontinuity noted in [Mathematical Explanation - External force](../mathematics.md#external-force).
