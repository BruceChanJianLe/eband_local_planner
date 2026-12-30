# Tuning Guide

This page is organized by symptom, not by parameter - start with what your robot is actually doing wrong. Every parameter mentioned links back to its full entry in the [Parameter Reference](parameters.md).

## Robot oscillates

**Why it happens:** oscillation is almost always a sign that some force-balance or control-loop gain is too aggressive relative to its counterpart, so the system overshoots its target every cycle instead of settling. Two independent places this can happen:

1. **In the band's own shape** - if `eband_internal_force_gain` and `eband_external_force_gain` are both large (even if their ratio looks reasonable), the *absolute* force magnitudes get large, and the fixed, small `num_iterations_eband_optimization` budget isn't enough for the bisection-based equilibrium search to actually settle a bubble before the sweep moves on - you'll see individual bubbles visibly jittering between cycles.
2. **In the trajectory controller** (holonomic mode only) - `k_prop`/`k_damp`/`virtual_mass` form a classic spring-mass-damper system; a `k_prop`-to-`k_damp` ratio pushed too high (underdamped) produces textbook velocity overshoot-and-correct oscillation.

In differential mode, a turn command which jitters or overshoots because the robot reacts late can be calmed with a `k_prop` of 2.0, but only together with [the settings to follow the global plan](#robot-deviates-from-global-path).

**Relevant parameters:** [`eband_internal_force_gain`](parameters.md#eband_internal_force_gain), [`eband_external_force_gain`](parameters.md#eband_external_force_gain), [`num_iterations_eband_optimization`](parameters.md#num_iterations_eband_optimization), [`k_prop`](parameters.md#k_prop), [`k_damp`](parameters.md#k_damp), [`virtual_mass`](parameters.md#virtual_mass).

**Expected tradeoffs:** lowering both force gains (keeping their ratio) reduces oscillation but also reduces how strongly the band reacts to new obstacles at all; raising `num_iterations_eband_optimization` fixes it "for free" in CPU-cheap terms but costs more per-cycle compute. In holonomic mode, increasing `k_damp` relative to `k_prop` (more damping) trades oscillation for a sluggish, slower-to-react response.

## Robot hugs walls

**Why it happens:** the band settled into a shape that runs closer to one obstacle than it should, most often because `eband_external_force_gain` is too low relative to `eband_internal_force_gain` - the "straighten the path" pull is winning over the "stay away from the wall" push wherever the global path already ran close to a wall. It can also happen if the `inflation_radius` of your local costmap is small: outside of the inflated area there is no repulsion at all (see [Common Failure Cases](failure-cases.md#incorrect-inflation-layer-configuration)). The same holds for a small `eband_obstacle_clearance`, if it is set.

**Relevant parameters:** [`eband_external_force_gain`](parameters.md#eband_external_force_gain) (raise it), [`eband_internal_force_gain`](parameters.md#eband_internal_force_gain) (or lower this instead), and the `inflation_radius` of the local costmap's inflation layer.

**Expected tradeoffs:** raising `eband_external_force_gain` too far overcorrects into hugging the *opposite* wall in a corridor (the band gets pushed by both sides and settles off-center), or makes the band twitchy near any obstacle at all. Try the [Obstacle Repulsion playground](playground/obstacle-repulsion.md) to build intuition for how much push a given gain actually produces before changing this on a real robot.

## Robot gets stuck

**Why it happens:** two very different mechanisms produce "stuck," and they call for opposite fixes:

- **The band itself fails to optimize** (see [Common Failure Cases - Band snapping](failure-cases.md#band-snapping-band-breaking)) - a gap between two bubbles can't be closed because an obstacle sits between them, a bubble's own position is found to be in collision, or the footprint collides somewhere along the band or on the way of the next command. This throws `nav2_core::NoValidControl`, and "stuck" here means nav2's recovery behaviors are kicking in (or failing to), not that the controller is quietly doing nothing.
- **The band is valid, but the trajectory controller's speed limit collapses to near zero** - usually the [braking-distance limit](mathematics.md#braking-distance-speed-limit) triggering because `max_acceleration` is set higher than the robot can really achieve (so the limit *thinks* it has more stopping margin than it does, and nav2's actual low-level safety logic separately refuses to command that speed) or because bubble radii are legitimately small in a cluttered area and `max_acceleration` is honestly (correctly) small, capping speed hard.

**Relevant parameters:** [`eband_min_relative_overlap`](parameters.md#eband_min_relative_overlap) (lower it, if bubbles are failing to connect in genuinely-passable space), [`max_acceleration`](parameters.md#max_acceleration), [`min_vel_lin`](parameters.md#max_vel_lin--min_vel_lin) (make sure it isn't fighting the braking-distance limit down near zero).

**Expected tradeoffs:** lowering `eband_min_relative_overlap` to get through tight spaces makes the connectivity check weaker everywhere, not just where you need it - see [narrow corridors](#robot-cannot-pass-narrow-corridors) below for the more targeted fix.

## Robot is slow in open space

**Why it happens:** the speed follows the bubble radius, and in open space the radius is limited to what the costmap proves: `inflation_radius` minus the inscribed radius of the robot. For example, a robot with a radius of 0.22 m and an `inflation_radius` of 0.55 m reaches 0.46 of `max_vel_lin` with otherwise default settings in differential mode (computed, not measured). Before this limit, bubbles in open space were larger than proven, and the same robot reached 0.77.

**Relevant parameters:** the `inflation_radius` of the local costmap's inflation layer (raise it), or in differential mode [`bubble_velocity_multiplier`](parameters.md) (raise it).

**Expected tradeoffs:** a larger `inflation_radius` costs some CPU time in the costmap and makes the band keep more distance to obstacles. A higher `bubble_velocity_multiplier` also raises the speed close to obstacles.

## Robot cuts corners

**Why it happens:** this is the internal (tension) force doing exactly what it's designed to do - straighten the path - a bit too enthusiastically relative to how much the external force is pushing back near the corner's obstacle. `eband_internal_force_gain` too high (or `eband_external_force_gain` too low) relative to each other is almost always the cause.

**Relevant parameters:** [`eband_internal_force_gain`](parameters.md#eband_internal_force_gain), [`eband_external_force_gain`](parameters.md#eband_external_force_gain).

**Expected tradeoffs:** this is the direct inverse problem of [hugging walls](#robot-hugs-walls) - the same two parameters, tuned in opposite directions. There generally isn't a value that's simultaneously "never cuts a corner" and "never hugs a wall too much" for every corridor geometry in your map; you're picking a working point on that spectrum. The [Elastic Constant playground](playground/elastic-constant.md) demo directly visualizes this trade-off by sweeping the internal-force gain against a fixed external force.

## Robot deviates from global path

**Why it happens:** by design, some deviation is expected - the whole point is to relax the sparse global path into something smoother and obstacle-aware. Beside a wall, the external force pushes the band away until it has left the inflated area, even if the plan keeps a safe distance already. *Excessive* deviation far from any obstacle points to the internal force pulling the band toward straight-line shortcuts that ignore the global planner's route choice (e.g. cutting across a room the global planner deliberately routed around). Since the elastic band has **no notion of the map beyond the local costmap's obstacles**, it has no way to know *why* the global path took a particular route - it will happily straighten across open floor space the global planner avoided for reasons (like keeping distance from a doorway) that don't show up as a local-costmap obstacle at all.

**Relevant parameters:** [`eband_internal_force_gain`](parameters.md#eband_internal_force_gain) (lower it to keep the band closer to the global path's original shape), [`eband_obstacle_clearance`](parameters.md#eband_obstacle_clearance) and [`eband_plan_force_gain`](parameters.md#eband_plan_force_gain) (set both to follow the plan and to leave it only close to obstacles), and in differential mode `bubble_velocity_multiplier`.

**Example:** for a robot of 0.38 m x 0.49 m at 0.5 m/s, a clearance of 0.3, a plan force gain of 2.0, an internal force gain of 0.5 and a `bubble_velocity_multiplier` of 3.0. In a simulation with a route 0.8 m beside a wall, the largest distance from the route beside the wall dropped from 0.31 m to 0.05 m.

In differential mode, add a [`k_prop`](parameters.md#k_prop) of 2.0. In a simulation of a robot which reacts 0.3 s late, 46 instead of 11 of 60 runs through a doorway succeeded, and the turn command jittered half as much. Two limits:

- Only together with the settings above. With the other defaults, 39 instead of 46 of 60 runs with a crossing person succeeded.
- Not in holonomic mode. The speed is proportional to `k_prop` / `k_damp` there, and the robot needed up to twice the time.

**Expected tradeoffs:** the robot passes obstacles as closely as the plan does, so the global planner has to keep the distance you want, and it drives slower there because the speed follows the bubble radius. Corners are still rounded, by about 0.3 m in the same simulation. If you need the local planner to *never* deviate from a globally-chosen route, an elastic-band-style planner is the wrong tool.

## Robot cannot pass narrow corridors

**Why it happens:** this is the most geometrically fundamental failure mode. Passing a corridor narrower than roughly `2 × eband_min_relative_overlap × (typical bubble radius)` means adjacent bubbles physically cannot satisfy the overlap test while both staying clear of the corridor walls - `fillGap()`'s bisection search for a valid midpoint bubble keeps finding the walls too close no matter where it interpolates, and the band is declared broken. See [Bubbles & the Bubble Chain - filling gaps](algorithm/bubbles.md#filling-gaps).

**Relevant parameters:** [`eband_min_relative_overlap`](parameters.md#eband_min_relative_overlap) (lower it - demands less overlap, so bubbles can be smaller/tighter and still count as connected), [`eband_tiny_bubble_expansion`](parameters.md#eband_tiny_bubble_expansion) (lower it - allows the band to accept genuinely tighter clearances as "not in collision" rather than declaring the corridor impassable), and - outside this plugin entirely - your local costmap's **robot footprint** and **inflation radius**, since an overly generous inscribed/circumscribed radius or inflation distance can make a corridor look narrower to the costmap than it physically is.

**Expected tradeoffs:** both in-plugin fixes weaken safety margins globally, not just in the one corridor that's failing - lowering `eband_min_relative_overlap` reduces the guaranteed verified overlap everywhere the band goes, and lowering `eband_tiny_bubble_expansion` reduces the effective minimum clearance the planner is willing to accept everywhere, not just in tight spots. If only *one* corridor in your map is the problem, it's usually better to fix the costmap's footprint/inflation configuration for that specific geometry than to loosen these two globally. Try the [Narrow Corridor Demo](playground/narrow-corridor.md) to see exactly how overlap requirement and bubble radius interact to make a gap passable or not.

Next: [Common Failure Cases](failure-cases.md) for a deeper diagnostic look at *why* the band breaks (not just how to tune around it), or straight to the [Interactive Playground](playground/index.md) to build intuition for any of the parameters above.
