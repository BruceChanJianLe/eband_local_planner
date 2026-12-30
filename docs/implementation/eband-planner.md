# `EBandPlanner`

Source: `include/eband_local_planner/eband_local_planner.hpp`, `src/eband_local_planner.cpp` (2249 lines - the bulk of the algorithm lives here).

This class owns exactly one thing: the current band (`std::vector<Bubble> elastic_band_`) and the logic to build, verify, and optimize it. It never publishes anything or talks to `tf`/lifecycle machinery directly - that's [`EBandPlannerROS`](ros-wrapper.md)'s job.

## Public surface

| Method | Purpose |
|---|---|
| `initialize(node, costmap_ros)` | Store the costmap pointer and the footprint |
| `setParameters(EBandConfig)` | Copy in the current parameter bundle |
| `setPlan(global_plan)` | Convert a fresh path into a band (`convertPlanToBand`), refine it |
| `setReferencePlan(plan)` | Update the plan which `addPlanForce()` pulls towards, without changing the band (called every cycle) |
| `addFrames(poses, add_front \| add_back)` | Splice new poses onto either end of the existing band (used every cycle to attach the current robot pose at the front and newly-visible plan poses at the back) |
| `updateInflationParameters()` | Read `cost_scaling_factor` and `inflation_radius` from the inflation layer |
| `isCommandCollisionFree(pose, command, in_final_goal_turn)` | [Check a command](#footprint-checks) with the footprint before it is sent |
| `optimizeBand(band_ends_at_goal)` | Run the full [optimization loop](#the-optimization-loop-optimizeband-modifybandartificialforce-applyforces-moveapproximateequilibrium) |
| `getBand()` / `getPlan()` | Read back the band as bubbles, or converted back to a pose sequence |

## Band construction - `convertPlanToBand`

`convertPlanToBand()` (`eband_local_planner.cpp:2164-2219`) walks the input pose list and computes a `Bubble` for each one via `calcObstacleKinematicDistance()` - see [Bubbles & the Bubble Chain](../algorithm/bubbles.md) and [Mathematical Explanation - Bubble expansion](../mathematics.md#bubble-expansion) for the cost-to-distance formula itself. If any pose's expansion comes back `0` (already in collision on the *local* costmap, even though the global planner thought it was fine), the whole conversion fails immediately - `setPlan()` propagates that failure up to `EBandPlannerROS`, which refuses the plan with `nav2_core::NoValidControl` and does not touch the costmap (see [Common Failure Cases](../failure-cases.md#plan-through-an-obstacle)).

## Refinement - `refineBand` / `removeAndFill` / `fillGap`

`refineBand()` (`739-778`) is a divide-and-conquer recursion over the whole band, via `removeAndFill()` (`781-941`):

- If the two ends of a sub-interval already overlap, everything strictly between them is redundant and gets erased.
- Otherwise it splits at the midpoint and recurses on both halves; after both halves succeed, it re-checks whether the bubbles just inside the split point can also be merged away.
- If two adjacent bubbles neither overlap nor have anything between them, that's a genuine gap, handled by `fillGap()` (`944-1085`) - see [Bubbles & the Bubble Chain - Filling gaps](../algorithm/bubbles.md#filling-gaps) for the recursive-bisection description. `fillGap()` failing (an obstacle sits at an interpolated midpoint) is what makes the whole band "broken" - see [Common Failure Cases](../failure-cases.md#band-snapping-band-breaking).

`interpolateBubbles()` (`1953-1994`) computes the actual midpoint used by `fillGap`: straight averaging for x/y/z, and the geodesic (`angles::normalize_angle`) midpoint for yaw. A code comment flags this as a simplification - a real spline or kinematically-aware interpolation was considered but never implemented, so gap-filling is always a straight-line guess, not a curve that respects the robot's turning radius.

## Forces - `getForcesAt` / `calcInternalForces` / `calcExternalForces` / `suppressTangentialForces`

These functions implement the formulas in [Mathematical Explanation](../mathematics.md), and `addPlanForce()` the one in the [Parameter Reference](../parameters.md#eband_plan_force_gain):

- `calcInternalForces()` (`1631-1706`) - the normalized-neighbor-pull formula.
- `calcExternalForces()` (`1709-1850`) - the six-point finite-difference gradient sample (edges at `center ± expansion` in x, y, and yaw).
- `suppressTangentialForces()` (`1896-1948`) - the vector-rejection that discards the along-path component.
- `addPlanForce()` (`1853-1893`) - adds the pull towards the global plan, if `eband_plan_force_gain` and `eband_obstacle_clearance` are set.
- `getForcesAt()` (`1591-1628`) is the thin wrapper that calls the first two, adds them together and then applies the other two.

`calcInternalForces()` and `suppressTangentialForces()` return early when `band.size() <= 2`, and so do `modifyBandArtificialForce()` and `applyForces()` - a band of just start+goal has no interior bubbles to push around.

!!! note "Known limitation: silently skipped external force at the map edge"
    If any of `calcExternalForces()`'s six probe points falls outside the costmap, the function doesn't error - it logs a debug message and leaves that bubble's external force uncomputed for this cycle (effectively zero contribution from that source). In practice this only matters right at the edge of the local costmap, where the band should be re-verified again next cycle anyway as the costmap window moves with the robot.

## The optimization loop - `optimizeBand` / `modifyBandArtificialForce` / `applyForces` / `moveApproximateEquilibrium`

Covered in full, formula-first, in [The Optimization Loop](../algorithm/optimization-loop.md) and [Mathematical Explanation](../mathematics.md#applying-a-force-the-adaptive-step). The code-level structure:

- `optimizeBand(std::vector<Bubble>&)` (`456-543`) - the outer loop: recompute every expansion, `refineBand`, then `num_optim_iterations_` repetitions of `modifyBandArtificialForce` + `refineBand`.
- `modifyBandArtificialForce()` (`1090-1244`) - one forward sweep (index 1 → size-2) then one backward sweep (size-2 → 1) over interior bubbles, calling `applyForces` on each.
- `applyForces()` (`1247-1454`) - moves one bubble by `expansion * force`, checks the result isn't in collision, checks connectivity to both neighbors is still satisfiable, and (if the move overshot) calls into `moveApproximateEquilibrium()`.
- `moveApproximateEquilibrium()` (`1457-1588`) - the bounded bisection search described in [Mathematical Explanation](../mathematics.md#equilibrium-approximation-bounded-bisection).

!!! note "Fixed bug: force-magnitude computation"
    Both `applyForces` and `moveApproximateEquilibrium` need to compare the *magnitude* of the old and new force to decide whether an overshoot is "significant." The original code computed that magnitude as `sqrt(F.x² + F.x² + Torque.z²)` - the `F.y` term was accidentally a second copy of `F.x`. This ROS2 port fixed it to the correct `sqrt(F.x² + F.y² + Torque.z²)`. Before the fix, the overshoot-significance test systematically double-weighted the x-component of force while ignoring y entirely, biasing which axis "won" the significance check. See [Common Failure Cases](../failure-cases.md) and [Code References](../code-references.md) for the full list of bugs fixed during the port.

## Footprint checks

The bubble radius covers the inscribed circle of the robot. The rest of the footprint is checked in two places:

- **Along the band**, at the end of `optimizeBand()`: `isBandInCollision()` moves the footprint from bubble to bubble. The heading is the direction of travel, because planners like NavFn do not set one, and the heading of the goal at the end. If only the optimization moved the band into a collision, the band without it is used. Otherwise `optimizeBand()` fails.
- **Before each command**: `isCommandCollisionFree()` simulates the command for one control period plus the braking distance, but beyond the control period not further than the next bubble or the target heading. Space outside of the costmap counts as unknown here, but as free along the band.

Both use `isPoseInCollision()`, which checks the cost at the center and every cell under the edges of the footprint. For a robot configured with `robot_radius`, the cost at the center is sufficient.

## Known dead code

Worth knowing about if you're reading the source directly, so you don't spend time chasing it:

- Force-vector publishing (`EBandVisualization::publishForce`/`publishForceList`) is only ever called from inside `#ifdef DEBUG_EBAND_` blocks, and that macro is commented out by default (`eband_local_planner.hpp:41`) - so in a normal build, no force-vector markers are published to RViz at all. See [Visualization](visualization.md).

Next: [`EBandTrajectoryCtrl`](trajectory-controller.md) - how the optimized band becomes a velocity command.
