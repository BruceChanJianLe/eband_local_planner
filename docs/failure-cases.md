# Common Failure Cases

The [Tuning Guide](tuning-guide.md) is organized around *behavioral* symptoms you can fix by adjusting parameters. This page is organized around *mechanisms* - what's actually going wrong internally, how to confirm it's really that mechanism (not something that merely looks similar), and how to fix the root cause rather than just the symptom.

## Oscillation

**Symptoms:** the band's bubbles (visible in RViz, or via the [Optimization Animation playground](playground/optimization-animation.md)) visibly jitter back and forth cycle-to-cycle without settling; or, downstream, the robot's commanded velocity swings between over- and under-shoot rather than smoothly approaching a target.

**Cause:** either the band-optimization force gains are large enough that the fixed, small `num_iterations_eband_optimization` budget can't let the bisection-based equilibrium search ([Mathematical Explanation](mathematics.md#equilibrium-approximation-bounded-bisection)) actually settle within one cycle, or (holonomic mode only) the virtual-mass spring-damper's `k_prop`/`k_damp` ratio is underdamped.

**Diagnosis:** watch the band directly in RViz (or the playground) across consecutive cycles. If individual bubble positions are visibly swinging, it's the band-optimization side. If the band looks stable but the commanded `Twist` itself oscillates, it's the trajectory-controller side (only possible in holonomic mode - the diff-drive control law has no dynamics to oscillate in this sense, only its proportional gains to worry about).

**Solution:** see [Tuning Guide - Robot oscillates](tuning-guide.md#robot-oscillates) for the specific parameters and tradeoffs.

## Local minima

**Symptoms:** the band settles into a stable shape that's clearly not the best available path - e.g. it stays pinned against one side of a wide-open space when a straighter route existed, or it gets stuck in a shape that routes around an obstacle the "wrong" way and stays there indefinitely even though it hasn't broken.

**Cause:** the elastic band is a **local** optimization - it only ever nudges the existing path's shape based on forces evaluated at the bubbles' current positions. It has no global search capability and cannot discover that a *topologically different* path (going around an obstacle on the other side, for instance) would be better. Whatever "basin" the global planner's path started in is the only basin the elastic band will ever explore.

**Diagnosis:** compare the elastic band's output plan against the raw global plan - if the global plan already commits to a suboptimal topology (e.g. it goes left around an obstacle when right would be shorter), the elastic band inherits that decision and cannot correct it; this isn't something you'll see change no matter how you tune `eband_internal_force_gain`/`eband_external_force_gain`.

**Solution:** this is fundamentally the global planner's responsibility, not something to fix by tuning the elastic band. If you're seeing persistent bad-topology paths, look at the global planner's own cost function/heuristics, or trigger a replan (nav2 behavior tree recovery) rather than expecting local force tuning to escape a bad global choice.

## Band snapping / band breaking

**Symptoms:** the controller abruptly reports `nav2_core::NoValidControl` (from `computeVelocityCommands`, or already from `setPlan`), often right as the robot approaches a narrow gap or a corner with a nearby obstacle.

**Cause:** `refineBand()`/`fillGap()` ([Bubbles & the Bubble Chain - filling gaps](algorithm/bubbles.md#filling-gaps)) discovered that two adjacent bubbles don't overlap *and* couldn't insert a valid bridging bubble anywhere along the straight-line interpolation between them, because every interpolated candidate came back with an expansion at or below `eband_tiny_bubble_expansion` - i.e. there's a real obstacle sitting between them, or the corridor is narrower than the overlap requirement allows (see [Tuning Guide - narrow corridors](tuning-guide.md#robot-cannot-pass-narrow-corridors)).

**Diagnosis:** this is the one failure mode with an explicit, unambiguous signal - the plugin throws rather than silently degrading. Check the controller server's logs for the specific exception; the band published to `eband/eband_visualization_array` right before the failure often visually shows the exact gap that couldn't be closed.

**Solution:** either it's a genuine, current obstacle (correct behavior - let nav2 replan), or it's a tuning issue - see [Tuning Guide - narrow corridors](tuning-guide.md#robot-cannot-pass-narrow-corridors) and [gets stuck](tuning-guide.md#robot-gets-stuck) for the specific parameters (`eband_min_relative_overlap`, `eband_tiny_bubble_expansion`) and their tradeoffs.

## Poor convergence

**Symptoms:** the band is technically valid (no thrown exceptions) but visibly hasn't settled into a smooth shape - it still looks kinked or doesn't seem to track newly-appeared obstacles for several cycles after they show up.

**Cause:** `num_iterations_eband_optimization` (default 3) is a small, fixed budget per cycle, not a residual-based convergence loop ([The Optimization Loop](algorithm/optimization-loop.md#sweeping-the-whole-band)) - a band that starts far from equilibrium (e.g. right after a large, sudden costmap change) may genuinely need more than one cycle's worth of sweeps to catch up.

**Diagnosis:** watch whether the band gradually smooths out over several *consecutive* control cycles rather than within a single cycle - that's expected and fine. It's only a problem if it never seems to finish converging even after many cycles with a static environment.

**Solution:** raise [`num_iterations_eband_optimization`](parameters.md#num_iterations_eband_optimization) (cheap fix, more CPU per cycle) or raise [`eband_equilibrium_approx_max_recursion_depth`](parameters.md#eband_equilibrium_approx_max_recursion_depth) if individual bubbles specifically seem to be the slow part (visible via the [Optimization Animation playground](playground/optimization-animation.md)).

## Incorrect inflation layer configuration

**Symptoms:** the robot is slower in open space than `max_vel_lin` allows, or it keeps little distance to obstacles, without any of the force-gain parameters looking obviously mistuned.

**Cause:** bubble radii are recovered from the costs of the inflation layer ([Bubbles & the Bubble Chain](algorithm/bubbles.md#where-the-radius-comes-from)), so they can only be as good as the inflation. A cell without inflation proves a free distance of `inflation_radius` minus the inscribed radius of the robot and no more. A small `inflation_radius` therefore means small bubbles, less repulsion from obstacles and a lower speed.

**Diagnosis:** look at the bubbles in open space in RViz. If all of them have the same radius, `inflation_radius` minus the inscribed radius, this limit is active.

**Solution:** increase the `inflation_radius` of the local costmap. In differential mode, a higher [`bubble_velocity_multiplier`](parameters.md) also brings the speed back.

!!! note "Fixed: `costmap_weight` had to match `cost_scaling_factor`"
    The decay rate used to be a second setting, and with a wrong value all distances were wrong. It is now read from the inflation layer. [`costmap_weight`](parameters.md#costmap_weight) is only a fallback for a costmap without this layer.

## Plan through an obstacle

**Symptoms:** `setPlan` throws `nav2_core::NoValidControl` although the global planner has found a plan.

**Cause:** the plan runs through an obstacle which only the local costmap shows. The plugin used to empty the local costmap and try again, and could then drive into the obstacle. Now it refuses the plan and leaves the costmap alone.

**Solution:** make sure that the global costmap gets the same sensor data. An obstacle which is not there any more has to be cleared by Nav2: its default behavior tree clears the local costmap and tries again after this error. With your own behavior tree, make sure that it does so too.

## Unknown space

**Symptoms:** `setPlan` throws `nav2_core::NoValidControl`, or the robot stops with the same error, although no obstacle is visible in the local costmap.

**Cause:** with `track_unknown_space` enabled, cells without information count as blocked. They used to count as free, so the band was planned through space no sensor had seen.

**Diagnosis:** show the local costmap in RViz and look for unknown cells on the path or under the footprint.

**Solution:** make sure that the sensors clear the space around the robot. If unknown cells are harmless in your setup, set [`allow_unknown`](parameters.md#allow_unknown) to `true`.

## Plan with a single pose

A robot which is already at its goal can get a plan with only the goal pose. The band needs two poses, so this used to fail the whole navigation at the goal. The pose of the robot is now added in front, and the robot turns to the heading of the goal.

A plan with only a goal *outside* of the local costmap window is still refused with `nav2_core::InvalidPath`.

## Bad footprint

**Symptoms:** the robot either grazes obstacles it should have cleared, or refuses to enter spaces that are genuinely passable (`nav2_core::NoValidControl`), in a way that doesn't correlate with any of the eband-specific parameters.

**Cause:** `getCircumscribedRadius()` (`conversions_and_types.cpp:206-224`) computes the robot's circumscribed-circle radius from `costmap_ros_->getRobotFootprint()`, and that radius is used pervasively throughout the planner and controller to convert angular quantities into linear "pseudo-distances" (see [Implementation Walkthrough - `EBandPlanner`](implementation/eband-planner.md)). The footprint itself is moved along the band and along each command before it is sent ([Footprint checks](implementation/eband-planner.md#footprint-checks)). If your footprint in the nav2 config is wrong (too large, too small, or degenerate - a single point or empty polygon), every one of those conversions and checks is wrong too.

**Diagnosis:** check your nav2 `local_costmap` footprint (or `robot_radius`) configuration against the robot's actual physical dimensions. A degenerate/empty footprint is specifically guarded against in this port - `getCircumscribedRadius()` falls back to a hardcoded 0.3m with a one-time warning rather than dividing by zero - so if you see that warning in the logs, your footprint configuration is effectively missing or malformed.

**Solution:** fix the footprint/`robot_radius` in your costmap configuration; this isn't something `eband_local_planner`'s own parameters can compensate for.

!!! note "Fixed: corners of long robots"
    Only the cost at the center of each bubble used to be checked, which covers the inscribed circle. A long robot could hit an obstacle with its front or its corners. A robot configured with `robot_radius` has no corners and is still checked at its center.

## TF problems

**Symptoms:** intermittent `nav2_core::ControllerTFError` exceptions, especially right after startup or after a lifecycle transition; or a robot that behaves as if its pose is lagging reality.

**Cause:** `computeVelocityCommands()` transforms the incoming pose into the costmap's global frame, and `transformGlobalPlan()` separately transforms the stored global plan into that same frame, both with a bounded 0.5s wait on the `tf2_ros::Buffer` (see [ROS & Nav2 Integration - TF](ros-integration.md#tf)). If the transform tree isn't fully connected yet (e.g. `odom`→`base_link` publishing hasn't started, or `map`→`odom` from a localization node is delayed), these throw rather than silently using a stale transform.

**Diagnosis:** `ros2 run tf2_ros tf2_echo <costmap_global_frame> <robot_base_frame>` and confirm it resolves promptly and continuously - any gaps or delays there will surface as intermittent `ControllerTFError`s from this plugin. Also check that the local costmap's configured global frame actually matches a frame your localization stack publishes to.

**Solution:** this is a transform-tree health issue outside this plugin's scope - ensure your localization/odometry nodes are up and publishing before the controller server starts sending goals, and that lifecycle activation order gives TF providers time to start publishing first.

Next: [Code References](code-references.md) for a direct index from any of these concepts to the exact function that implements it.
