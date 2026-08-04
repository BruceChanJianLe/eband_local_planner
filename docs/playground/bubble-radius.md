# Playground: Bubble Radius

Drag the blue bubble around the canvas. Its radius - the **expansion** - is recomputed live from its distance to the nearest obstacle, exactly like `calcObstacleKinematicDistance()` does from a real costmap (see [Bubbles & the Bubble Chain](../algorithm/bubbles.md#where-the-radius-comes-from)). The dashed circle around the obstacle marks the edge of its "influence region" - the `Inflation radius` slider - beyond which the bubble's radius stops growing, the same way a real costmap's inflation layer has a finite radius beyond which cost (and therefore recovered distance) is flat.

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-bubble-radius" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-br-inflation">Inflation radius (stand-in for the costmap's influence region)</label>
<input type="range" id="pg-br-inflation" min="30" max="160" step="1" value="90">
<span class="slider-value" data-value-for="pg-br-inflation">90</span>
</div>
<p class="playground-readout">Bubble expansion (radius): <strong><span id="pg-br-readout">-</span></strong></p>
<p class="playground-hint">Drag the blue bubble center anywhere on the canvas.</p>
</div>
</div>

## What to notice

- Right next to the obstacle, the radius is (near) zero - the bubble has no free space; this is what `EBandPlanner::convertPlanToBand()` rejects outright if it happens to the very first or last bubble.
- As you drag away, the radius grows roughly linearly with distance - the geometric heart of what the log-cost inversion in the real implementation is trying to recover.
- Past the dashed "inflation radius" boundary, the radius stops growing entirely - this is the truncation the [Mathematical Explanation](../mathematics.md#bubble-expansion) page flags as a known source of a small force discontinuity (see [Obstacle Repulsion](obstacle-repulsion.md)).
- Try shrinking the inflation radius slider - it's the same effect as a smaller inflation radius in a real costmap: bubbles saturate to their maximum size much closer to obstacles.
