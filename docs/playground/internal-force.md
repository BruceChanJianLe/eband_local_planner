# Playground: Internal Force

There are no obstacles in this scene - just a band pinned at both ends, so you can see the **internal (tension) force** in isolation, exactly as computed by `calcInternalForces()` (see [Internal & External Forces](../algorithm/forces.md#internal-force-straighten-out) and [Mathematical Explanation](../mathematics.md#internal-force)).

Drag any interior bubble to "pluck" the band out of a straight line, then press **Relax** and watch it pull itself straight again. The blue arrows show each bubble's current internal force. Raise the gain slider and watch the same kink straighten out faster and more forcefully.

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-internal-force" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-if-gain">eband_internal_force_gain</label>
<input type="range" id="pg-if-gain" min="0.1" max="3" step="0.1" value="1.0">
<span class="slider-value" data-value-for="pg-if-gain">1.0</span>
</div>
<div class="playground-buttons">
<button id="pg-if-play" type="button">Relax</button>
<button id="pg-if-pluck" type="button">Pluck</button>
</div>
<p class="playground-hint">Drag any of the middle bubbles to create a kink, then press Relax.</p>
</div>
</div>

## What to notice

- Weak gain: the band relaxes slowly, taking many sweeps to approach a straight line.
- Moderate gain: it settles in just a few sweeps - this is close to the real default (`1.0`).
- Strong gain: it snaps straight almost immediately - in a real scene with obstacles, this is exactly the setting that causes [corner-cutting](../tuning-guide.md#robot-cuts-corners), because the same aggressive straightening pull would just as happily cut through an obstacle that a weaker external force couldn't counteract.
- Notice the force arrows shrink as bubbles approach the straight line - each neighbor's pull is a *unit vector*, not scaled by distance, so it's the *cancellation* between opposing pulls (not a shrinking force) that brings the net force to zero. See [Mathematical Explanation - Internal force](../mathematics.md#internal-force).
