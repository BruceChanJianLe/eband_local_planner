# The Optimization Loop

[Internal & External Forces](forces.md) explained *what* force acts on a bubble. This page explains what happens once that force is computed: how far a bubble actually moves, what happens if it moves too far, and how the whole chain is swept repeatedly.

## One bubble's move: adaptive step size

Once a bubble's combined, tangentially-suppressed force is known, `applyForces()` (`eband_local_planner.cpp:1245-1452`) moves it by:

```
new_pose = old_pose + expansion * force
```

Note the step size isn't a fixed learning rate - it's the bubble's **own current expansion**. A bubble sitting in wide open space (large expansion) is allowed to take a big step; a bubble squeezed close to an obstacle (small expansion) is only allowed to nudge a little. This is a cheap, local proxy for "how far can I move before I need to re-check anything" - exactly the same intuition as an adaptive step size in gradient descent, but derived directly from geometry that's already being tracked anyway.

After moving, the new position's expansion is recomputed from the costmap. Two things can happen:

- **The new position is in collision** (or off the map) → the move is discarded outright. That one bubble simply doesn't update this round; the rest of the sweep continues.
- **The new position is valid** → the bubble accepts it, *provisionally* (see the next section for when that gets refined further), and its connectivity to both neighbors is re-checked (using the same [overlap test](bubbles.md#what-makes-two-bubbles-connected) from the bubbles page - inserting a gap-filling bubble if needed, or discarding the whole move if the gap turns out to be unfillable).

## When a step overshoots: the equilibrium approximation

A fixed step of "current expansion × force" is a reasonable heuristic, but it can overshoot - especially for a bubble oscillating between two competing pulls (a wall on one side, the path's own tension on the other). The planner detects this by comparing the **new** force at the moved position against the **old** force that produced the move:

```mermaid
flowchart TB
    Move["Take the step"] --> Check{"Does the new force<br/>point opposite the old one?"}
    Check -- no --> Accept["Accept - no overshoot detected"]
    Check -- yes --> Big{"Is the new force still<br/>large relative to the old one?"}
    Big -- no, it settled down --> Accept2["Accept - close enough to equilibrium"]
    Big -- yes, still significant --> Bisect["Halve the step, try again<br/>(recursive, bounded depth)"]
```

A sign flip between the old and new force is the tell-tale sign of overshoot - imagine a ball rolling past the bottom of a valley and starting to climb the other side; the restoring force now points backward. If that reversed force is still large (specifically: bigger than `eband_equilibrium_relative_overshoot` - default 75% - of the force that caused the original step, *and* above an absolute noise floor, `eband_significant_force_lower_bound`, default 0.15), the planner doesn't just accept the overshoot - it retries with **half the step size**, in `moveApproximateEquilibrium()` (`eband_local_planner.cpp:1455-1586`). This repeats, halving again each time, until either the overshoot stops being significant or a recursion limit is hit (`eband_equilibrium_approx_max_recursion_depth`, default 4).

This is a **bounded bisection search** for a local force balance point - not a full line search to convergence, and it doesn't pretend to be. After the depth limit, it simply keeps whatever position it landed on, even if that's not a perfect equilibrium. That's an intentional trade-off: a perfectly-converged equilibrium every cycle isn't worth the computation when the whole band gets re-optimized again next cycle anyway.

## Sweeping the whole band

Moving one bubble changes the geometry its neighbors see, so a single pass over the bubbles isn't enough to let the effect propagate. `modifyBandArtificialForce()` (`eband_local_planner.cpp:1088-1242`) sweeps across every interior bubble **forward** (start-to-goal), then immediately **backward** (goal-to-start), within a single call. Sweeping in both directions in the same pass means information from both ends of the chain gets a chance to influence bubbles in the middle within one call, rather than only propagating one bubble per direction per call.

`EBandPlanner::optimizeBand()` (`eband_local_planner.cpp:454-541`) is the outer loop that ties everything together, once per control cycle:

```mermaid
flowchart LR
    A["Recompute every bubble's<br/>expansion from the live costmap"] --> B{"Any bubble now<br/>in collision?"}
    B -- yes --> Fail["Abort - band invalid"]
    B -- no --> C["refineBand(): close gaps,<br/>drop redundant bubbles"]
    C --> D["modifyBandArtificialForce():<br/>one forward+backward sweep"]
    D --> E{"num_iterations_eband_optimization<br/>reached?"}
    E -- no --> C
    E -- yes --> F["Band ready for the<br/>trajectory controller"]
```

`num_iterations_eband_optimization` defaults to **3** - three full forward+backward sweeps, each preceded by a re-check that the band is still gap-free. This is a small, fixed budget, not a convergence-monitored loop: there's no residual/energy check that says "keep going until the band stops changing." Three sweeps is simply judged (empirically, by the original authors) to be enough to meaningfully relax a path in the time available at typical controller frequencies (10-20 Hz), while staying cheap enough to redo from scratch every single cycle as the robot moves and the costmap updates.

## What "convergence" means in practice

Because the loop runs a fixed number of times rather than until some tolerance is met, don't think of this as "solving an optimization problem to completion" the way you might with, say, a nonlinear least-squares solver. Instead:

- Each *individual* bubble move tries to find a reasonable local force balance (via the bisection approximation above) before the sweep moves on.
- The *whole band* gets a small, fixed number of chances to propagate those local adjustments across the chain.
- Because this whole process re-runs from the band's current state every control cycle - not from scratch each time - a band that's already close to equilibrium from the previous cycle only needs small touch-ups this cycle. In steady state (robot moving through a static-ish environment), the band effectively stays continuously refined even though no single call ever fully "solves" it.

Where this breaks down - and how to recognize it - is covered in the [Tuning Guide](../tuning-guide.md) (e.g. increasing `num_iterations_eband_optimization` if you see the band visibly hunting/oscillating rather than settling) and [Common Failure Cases](../failure-cases.md).

## Watch it happen

The [Optimization Animation](../playground/optimization-animation.md) playground demo runs exactly this loop - refine, sweep forward, sweep backward, repeat - with a play/pause/scrub control so you can step through iteration 0, 1, 2, ... and watch individual bubbles find their equilibrium (or, with an aggressive obstacle placed just so, watch a band snap and fail to close a gap).

Next: [Mathematical Explanation](../mathematics.md) - every formula from this and the previous two pages, written out precisely.
