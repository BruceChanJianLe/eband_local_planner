# Playground: Elastic Constant

This demo fixes an obstacle just off the straight-line path between start and goal, and lets you sweep the **internal force gain** (`eband_internal_force_gain`) - the "elastic constant" of the band - from weak to strong, while the external force gain stays fixed. Watch how the equilibrium shape changes: this is the exact tug-of-war behind [Robot cuts corners](../tuning-guide.md#robot-cuts-corners) and [Robot hugs walls](../tuning-guide.md#robot-hugs-walls) in the Tuning Guide.

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-elastic-constant" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-ec-gain">eband_internal_force_gain (elastic constant)</label>
<input type="range" id="pg-ec-gain" min="0.1" max="4" step="0.05" value="1.0">
<span class="slider-value" data-value-for="pg-ec-gain">1.0</span>
</div>
<div class="playground-buttons">
<button id="pg-ec-low" type="button">Low</button>
<button id="pg-ec-med" type="button">Medium</button>
<button id="pg-ec-high" type="button">High</button>
</div>
<p class="playground-hint">Drag the obstacle to change how much it's in the way.</p>
</div>
</div>

## What to notice

- **Low elasticity** - the band bows generously around the obstacle, but may sag more than necessary in open space near the ends (less "spring" pulling it taut).
- **Medium elasticity** (close to the real default, `1.0`) - a balanced compromise: clears the obstacle with a reasonable margin, without excess slack elsewhere.
- **High elasticity** - the band pulls itself almost perfectly straight end-to-end, shaving the margin around the obstacle down to whatever the (fixed) external force gain can still hold - push this too far and the straightening pull can overpower the repulsion entirely, cutting uncomfortably close to (or, with a large enough gain and small enough obstacle, straight through) the obstacle. If you see the "band broken" indicator, you've found the point where the obstacle and the path candidate no longer admit a valid overlapping-bubble solution at all.

This is precisely why [Parameter Reference - `eband_internal_force_gain`](../parameters.md#eband_internal_force_gain) stresses tuning it *jointly* with `eband_external_force_gain` rather than in isolation - it's the ratio between the two that determines where the band settles, not either value alone.
