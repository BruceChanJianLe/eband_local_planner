# Playground: Narrow Corridor Demo

Two walls form a corridor the band has to pass through. This demo isolates exactly the failure mode described in [Tuning Guide - Robot cannot pass narrow corridors](../tuning-guide.md#robot-cannot-pass-narrow-corridors): whether the corridor is passable depends on the **combination** of corridor width, how much overlap bubbles are required to have, and how strongly obstacles push bubbles around - not on any single one of those in isolation.

<div class="playground">
<div class="playground-canvas-wrap">
<canvas id="pg-narrow-corridor" width="600" height="360"></canvas>
</div>
<div class="playground-controls">
<div class="slider-row">
<label for="pg-nc-width">Corridor width</label>
<input type="range" id="pg-nc-width" min="40" max="160" step="2" value="90">
<span class="slider-value" data-value-for="pg-nc-width">90</span>
</div>
<div class="slider-row">
<label for="pg-nc-obstacle-gain">eband_external_force_gain (obstacle weight)</label>
<input type="range" id="pg-nc-obstacle-gain" min="0.2" max="6" step="0.1" value="2.0">
<span class="slider-value" data-value-for="pg-nc-obstacle-gain">2.0</span>
</div>
<div class="slider-row">
<label for="pg-nc-overlap">eband_min_relative_overlap</label>
<input type="range" id="pg-nc-overlap" min="0.3" max="0.9" step="0.02" value="0.7">
<span class="slider-value" data-value-for="pg-nc-overlap">0.70</span>
</div>
<div class="slider-row">
<label for="pg-nc-bubble">Bubble radius cap (inflation radius)</label>
<input type="range" id="pg-nc-bubble" min="15" max="70" step="1" value="40">
<span class="slider-value" data-value-for="pg-nc-bubble">40</span>
</div>
<p class="playground-readout" id="pg-nc-status">-</p>
</div>
</div>

## What to notice

- With a **wide** corridor, none of the other sliders matter much - everything passes.
- Narrow the corridor, then try **`eband_min_relative_overlap` low vs. high**: a lower overlap requirement can pass a corridor that a higher one declares broken, because bubbles are allowed to be considered "connected" with less verified clearance between them. This is exactly the tradeoff called out in [Parameter Reference - `eband_min_relative_overlap`](../parameters.md#eband_min_relative_overlap): it buys passability at the cost of a weaker guarantee everywhere else the band goes, not just here.
- Try **large vs. small bubble radius cap**: counter-intuitively, a *smaller* maximum bubble radius can make a tight corridor easier to pass - bubbles near the walls are forced smaller anyway by their surroundings, but a large radius cap elsewhere in the band doesn't help the corridor itself; the real constraint is always the walls' own local geometry, not the cap.
- Try **obstacle weight low vs. high**: a very high `eband_external_force_gain` in a narrow corridor can push bubbles hard enough toward the centerline that they overshoot side to side each sweep rather than settling - watch for visible jitter in the band right in the corridor at high settings, another instance of the [oscillation](../failure-cases.md#oscillation) failure mode.
