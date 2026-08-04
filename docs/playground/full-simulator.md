# Full Parameter Playground

Every slider here maps to a real `eband_local_planner` parameter, all acting on the same live scene at once - drag the robot, goal, or obstacles, and watch the global path (dashed), the elastic band (solid), the bubbles, and the internal/external force vectors all update together, continuously, exactly the way the real planner re-optimizes every control cycle against a live costmap.

<div class="playground playground-wide">
<div class="playground-canvas-wrap">
<canvas id="pg-full-simulator" width="760" height="420"></canvas>
</div>
<div class="playground-controls playground-controls-grid">
<div class="slider-row">
<label for="pg-fs-internal">eband_internal_force_gain</label>
<input type="range" id="pg-fs-internal" min="0.1" max="4" step="0.1" value="1.0">
<span class="slider-value" data-value-for="pg-fs-internal">1.0</span>
</div>
<div class="slider-row">
<label for="pg-fs-external">eband_external_force_gain</label>
<input type="range" id="pg-fs-external" min="0.2" max="6" step="0.1" value="2.0">
<span class="slider-value" data-value-for="pg-fs-external">2.0</span>
</div>
<div class="slider-row">
<label for="pg-fs-overlap">eband_min_relative_overlap</label>
<input type="range" id="pg-fs-overlap" min="0.3" max="0.9" step="0.02" value="0.7">
<span class="slider-value" data-value-for="pg-fs-overlap">0.70</span>
</div>
<div class="slider-row">
<label for="pg-fs-iterations">num_iterations_eband_optimization</label>
<input type="range" id="pg-fs-iterations" min="1" max="10" step="1" value="3">
<span class="slider-value" data-value-for="pg-fs-iterations">3</span>
</div>
<div class="slider-row">
<label for="pg-fs-tiny">eband_tiny_bubble_expansion</label>
<input type="range" id="pg-fs-tiny" min="0.1" max="8" step="0.1" value="0.5">
<span class="slider-value" data-value-for="pg-fs-tiny">0.5</span>
</div>
<div class="slider-row">
<label for="pg-fs-recursion">eband_equilibrium_approx_max_recursion_depth</label>
<input type="range" id="pg-fs-recursion" min="0" max="8" step="1" value="4">
<span class="slider-value" data-value-for="pg-fs-recursion">4</span>
</div>
<div class="slider-row">
<label for="pg-fs-overshoot">eband_equilibrium_relative_overshoot</label>
<input type="range" id="pg-fs-overshoot" min="0.1" max="0.95" step="0.05" value="0.75">
<span class="slider-value" data-value-for="pg-fs-overshoot">0.75</span>
</div>
<div class="slider-row">
<label for="pg-fs-significant">eband_significant_force_lower_bound</label>
<input type="range" id="pg-fs-significant" min="0.02" max="1" step="0.02" value="0.15">
<span class="slider-value" data-value-for="pg-fs-significant">0.15</span>
</div>
<div class="slider-row">
<label for="pg-fs-maxexp">Bubble radius cap (inflation radius)</label>
<input type="range" id="pg-fs-maxexp" min="15" max="70" step="1" value="45">
<span class="slider-value" data-value-for="pg-fs-maxexp">45</span>
</div>
</div>
<p class="playground-readout" id="pg-fs-status">-</p>
<p class="playground-hint">Drag the robot, goal, or any obstacle. Blue arrows = internal force, red arrows = external force.</p>
</div>

## Suggested experiments

- Set `eband_internal_force_gain` and `eband_external_force_gain` both high, then drag the goal into a tight gap between two obstacles - watch for the oscillation described in [Tuning Guide - Robot oscillates](../tuning-guide.md#robot-oscillates).
- Push `num_iterations_eband_optimization` down to 1 and watch the band visibly lag behind a moved obstacle for several ticks before catching up - then push it up to 10 and watch it catch up almost immediately, at the (invisible here, but real in production) cost of more CPU per cycle.
- Lower `eband_min_relative_overlap` and `eband_tiny_bubble_expansion` together, then squeeze two obstacles close together - find the point where a corridor flips from **broken** to **passable**, and notice how much closer together the obstacles can get before that happens, compared to the defaults.
- Set `eband_equilibrium_approx_max_recursion_depth` to 0 (disables the bisection refinement entirely) and compare the band's steady-state jitter against the default of 4 - this isolates exactly what that refinement step buys you, described in [The Optimization Loop](../algorithm/optimization-loop.md#when-a-step-overshoots-the-equilibrium-approximation).

This is the same engine used by every other demo on this site - if a combination of sliders here produces behavior you don't understand, the [Parameter Reference](../parameters.md) and [Tuning Guide](../tuning-guide.md) are the two pages to cross-check it against.
