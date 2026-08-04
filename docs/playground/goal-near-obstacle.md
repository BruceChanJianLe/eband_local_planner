# Playground: Goal Near Obstacle

Drag the **robot** (green), the **goal** (yellow), or either **obstacle** (red) anywhere on the canvas. The band rebuilds a straight-line starting guess between robot and goal whenever you move either endpoint, then continuously re-optimizes against wherever the obstacles currently are - exactly the situation the planner faces when a goal happens to sit close to clutter.

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-goal-near-obstacle" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-gno-external">eband_external_force_gain</label>
<input type="range" id="pg-gno-external" min="0.2" max="6" step="0.1" value="2.0">
<span class="slider-value" data-value-for="pg-gno-external">2.0</span>
</div>
<div class="slider-row">
<label for="pg-gno-internal">eband_internal_force_gain</label>
<input type="range" id="pg-gno-internal" min="0.1" max="4" step="0.1" value="1.0">
<span class="slider-value" data-value-for="pg-gno-internal">1.0</span>
</div>
<p class="playground-readout" id="pg-gno-status">-</p>
<p class="playground-hint">Drag the robot, the goal, or either obstacle.</p>
</div>
</div>

## What to notice

- Drag the goal directly behind an obstacle (from the robot's point of view) - the band has to curve around it, since neither endpoint moves on its own, only the interior bubbles deform.
- Drag the goal so close to an obstacle that no valid bubble radius exists there at all - watch the band report **broken**, mirroring `EBandPlanner::convertPlanToBand()`'s real refusal to build a band through a goal pose that's already in collision (see [Bubbles & the Bubble Chain](../algorithm/bubbles.md#from-a-path-to-a-bubble-chain)).
- With two obstacles close together, try dragging the goal so the only route is *between* them - this is a live, freeform version of the [Narrow Corridor Demo](narrow-corridor.md), except now you control the geometry directly instead of a width slider.
