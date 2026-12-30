# Parameter Reference

Every parameter lives in the `EBandConfig` struct (`conversions_and_types.hpp:77-118`), is declared with its default in `EBandPlannerROS::loadParameters()` (`eband_local_planner_ros.cpp:102-161`), and can be changed at runtime via `ros2 param set` (all of them are wired into `dynamicParametersCallback`). They're grouped below the same way the underlying control law groups them, not alphabetically - read a group together and the parameters make more sense as a set.

Each entry follows the same template: **what it is**, **default**, **source**, **what it means mathematically**, **what it does to robot behavior in practice**, **a realistic range**, and **the mistake people actually make with it**.

## Goal tolerance & velocity bounds

??? note "`xy_goal_tolerance` - default `0.1` m - `eband_trajectory_controller.cpp` (`tolerance_trans_`, used in both control modes)"
    **Math meaning:** the radius (in the band's own moving frame) inside which the controller stops treating the goal as "still driving toward" and switches to the final in-place-rotation state.

    **Practical effect:** too tight, and the robot can hunt right at the goal, never quite satisfying the tolerance if odometry noise keeps it just outside; too loose, and it starts rotating toward final heading while still meaningfully far from the goal position.

    **Recommended range:** 0.05 - 0.2 m for typical indoor robots; must be **≤** the nav2 goal checker's own `xy_goal_tolerance` (this plugin's internal check is a *pre*-check, not the authoritative one nav2 uses to end the task - see the mistake below).

    **Common mistake:** setting this *larger* than nav2's goal checker tolerance. The plugin will think it's reached the goal and start the final rotation, while nav2's own goal checker (which is what actually ends the navigation task) is still waiting for a tighter tolerance - the robot can appear to "finish early" and then sit there rotating without the task ever completing.

??? note "`yaw_goal_tolerance` - default `0.05` rad - `eband_trajectory_controller.cpp` (`tolerance_rot_`)"
    **Math meaning:** the final heading error, below which the in-place rotation state reports `goal_reached = true`.

    **Practical effect:** too tight and the robot oscillates trying to nail an exact heading (especially with laggy odometry); too loose and the robot's final heading is visibly off from what you asked for.

    **Recommended range:** 0.02 - 0.1 rad. Must be **≤** nav2's own goal checker yaw tolerance, for the same reason as `xy_goal_tolerance` above.

<a id="max_vel_lin--min_vel_lin"></a>
??? note "`max_vel_lin` / `min_vel_lin` - defaults `0.75` / `0.1` m/s - used throughout `eband_trajectory_controller.cpp`"
    **Math meaning:** hard clamps applied by `limitTwist()` (and the diff-drive control law) to the commanded linear speed, in either direction.

    **Practical effect:** `max_vel_lin` is your top speed ceiling - it also gets scaled down automatically by `setSpeedLimit()` for nav2 speed-restricted zones (see [ROS & Nav2 Integration](ros-integration.md)). `min_vel_lin` prevents the robot from crawling at a speed too low to reliably move at all (some bases stall below a minimum PWM/velocity).

    **Recommended range:** set `max_vel_lin` to your robot's real safe cruising speed, not its absolute max. `min_vel_lin` should be just above whatever speed your base's low-level controller can't reliably execute (often 0.05-0.15 m/s for small differential-drive robots).

    **Common mistake:** setting `min_vel_lin` too high relative to `max_vel_lin` - combined with the goal-approach slowdown in diff-drive mode (which can request as low as 0.15 m/s near the goal), a high floor can make the final approach to the goal jerky or overshoot-prone.

??? note "`max_vel_th` / `min_vel_th` - defaults `1.0` / `0.0` rad/s"
    **Math meaning:** the same clamps as above, for angular velocity.

    **Practical effect:** `max_vel_th` bounds how fast the robot can turn, which directly interacts with `rotation_threshold_multiplier` and the in-place-rotation logic - a low `max_vel_th` combined with a low `rotation_threshold_multiplier` (frequent in-place rotations) makes the robot look sluggish at every heading change.

    **Recommended range:** 0.5 - 2.0 rad/s depending on how aggressively your platform can turn safely.

??? note "`min_in_place_vel_th` - default `0.0` rad/s"
    **Math meaning:** floor applied specifically to in-place rotation commands (both the final-goal rotation and the toward-next-bubble rotation in diff-drive mode).

    **Practical effect:** on real hardware, a commanded angular velocity that's technically nonzero but below the drivetrain's actual turning threshold results in *no motion at all* while the controller thinks it commanded a turn. This parameter exists specifically to guarantee in-place rotations are commanded at a speed the base can actually execute.

    **Recommended range:** 0.0 for simulation; on real hardware, measure the smallest angular velocity your base reliably responds to and set this just above it.

??? note "`in_place_trans_vel` - default `0.0` m/s - `limitTwist()`"
    **Math meaning:** the threshold below which a commanded linear speed is reinterpreted as "this is actually an in-place rotation request" - `limitTwist()` then zeroes the linear components and applies `min_in_place_vel_th` to the angular component.

    **Practical effect:** lets small residual linear-velocity noise near a rotation command get cleaned up into a "pure" rotation rather than a slow, jittery arc.

    **Recommended range:** small and non-negative, e.g. 0.0 - 0.05 m/s. Leaving it at the default is fine for most robots.

## Control law gains (holonomic mode)

Except for `k_prop`, which is also the turning gain in differential mode, these only matter when `differential_drive: false` (see [`EBandTrajectoryCtrl` - Holonomic mode](implementation/trajectory-controller.md#holonomic-mode-differential_drive-false)); for the default diff-drive mode, skip to the next section.

<a id="k_prop"></a>
??? note "`k_prop` - default `4.0` - `getTwist()`, `getTwistDifferentialDrive()` (`k_p_`)"
    **Math meaning:** the proportional (spring stiffness) gain in $\vec{v}_{\text{desired}} = (k_p/k_\nu)\vec{e}$ - see [Mathematical Explanation](mathematics.md#the-trajectory-controllers-control-law-holonomic-mode).

    **Practical effect:** higher `k_prop` (relative to `k_damp`) makes the equilibrium velocity larger for the same positional error - the robot tries to close the gap to the band faster. In differential mode it is the gain from the heading error to the turn command.

    **Recommended range:** in differential mode 2.0 together with [the settings to follow the global plan](tuning-guide.md#robot-deviates-from-global-path), otherwise the default. In holonomic mode 2.0 - 8.0, kept in a roughly 1:1 to 1.5:1 ratio with `k_damp` - pushing this ratio too far in either direction is the single biggest cause of oscillation in holonomic mode (see [Tuning Guide - robot oscillates](tuning-guide.md#robot-oscillates)).

    **Common mistake:** setting 2.0 in holonomic mode without lowering `k_damp`. The speed there is proportional to `k_prop` / `k_damp`, so the robot gets much slower.

<a id="k_damp"></a>
??? note "`k_damp` - default `3.5` - `getTwist()` (`k_nu_`)"
    **Math meaning:** the damping gain, appearing both in the equilibrium-velocity ratio and in the acceleration law $\vec{a} = (k_\nu/m)(\vec{v}_{\text{desired}} - \vec{v}_{\text{current}})$.

    **Practical effect:** higher `k_damp` (relative to `virtual_mass`) makes the robot accelerate toward its target velocity faster - too high and combined with a low `virtual_mass`, the response becomes twitchy; too low and the robot feels sluggish to start moving.

    **Recommended range:** 2.5 - 6.0.

<a id="virtual_mass"></a>
??? note "`virtual_mass` - default `0.75` - `getTwist()` (`virt_mass_`)"
    **Math meaning:** the $m$ in $F = ma$ - how much the simulated velocity resists being changed by the damping force.

    **Practical effect:** a heavier virtual mass makes the whole system feel more inertial and smooth, but slower to react to sudden band changes (e.g. an obstacle appearing); a lighter one reacts faster but is more prone to overshoot/oscillation.

    **Recommended range:** 0.3 - 1.5. Think of this as tuning "how much like a heavy vs. light physical object should the control response feel."

??? note "`max_translational_acceleration` / `max_rotational_acceleration` - defaults `0.5` / `1.5` - `getTwist()`, `isCommandCollisionFree()`"
    **Math meaning:** in holonomic mode, hard clamps on the virtual-mass acceleration law's output, independent of `max_acceleration` (below, which is used for a different purpose - the braking-distance speed limit).

    **Practical effect:** these are what actually prevent the holonomic control law from commanding an unrealistically sharp acceleration change in one control cycle, regardless of how aggressive `k_prop`/`k_damp`/`virtual_mass` are set. In **both** control modes they are also the deceleration assumed when a command is [checked with the footprint](implementation/eband-planner.md#footprint-checks): lower values mean a longer braking distance, so obstacles are noticed earlier.

    **Recommended range:** match your robot's real safe acceleration limits (in m/s² and rad/s² respectively).

    **Common mistake:** leaving these at values the base cannot reach because "they only matter in holonomic mode" - the check then assumes a shorter braking distance than the robot really has.

<a id="ctrl_rate"></a>
??? note "`ctrl_rate` - default `10.0` Hz - `getTwist()` (`ctrl_freq_`)"
    **Math meaning:** $\Delta t = 1/\texttt{ctrl\_rate}$, the timestep used in the holonomic control law's Euler integration `last_vel_ += a / ctrl_rate` (see [Mathematical Explanation](mathematics.md#the-trajectory-controllers-control-law-holonomic-mode)).

    **Practical effect:** this needs to match the real rate at which nav2's controller server actually calls this plugin (`controller_frequency`), not just be "a reasonable-sounding number" - see [ROS & Nav2 Integration - Controller frequency](ros-integration.md#controller-frequency-and-ctrl_rate). A mismatch doesn't throw an error; it just makes the simulated virtual-mass dynamics run at the wrong effective speed relative to real time.

    **Recommended range:** set exactly equal to your nav2 `controller_server`'s `controller_frequency`.

    **Common mistake:** changing `controller_frequency` in the controller server config without updating `ctrl_rate` to match (or vice versa) - this silently desyncs the holonomic control law's timestep from real elapsed time.

??? note "`rotation_correction_threshold` - default `0.5` m - `getTwist()`"
    **Math meaning:** the distance-to-goal above which the holonomic controller overrides the look-ahead-based angular deviation with a direct proportional heading-alignment term, and de-rates translational speed while turning sharply.

    **Practical effect:** without this, far from the goal the robot might try to track the raw look-ahead deviation vector even when that means driving somewhat sideways relative to its heading; this override keeps the robot's nose pointed roughly the way it's driving for most of the journey, only trusting the raw look-ahead deviation once very close to the goal.

    **Recommended range:** 0.3 - 1.0 m. Only relevant in holonomic mode; has no effect when `differential_drive: true`.

## Diff-drive-only parameters

`differential_drive: true` is the default and typically the right choice for non-holonomic (differential-drive, or Ackermann-ish) bases.

??? note "`differential_drive` - default `true`"
    **Math meaning:** selects which of the two entirely different control laws in [`EBandTrajectoryCtrl`](implementation/trajectory-controller.md) runs.

    **Practical effect:** this is the single most consequential parameter in the whole controller - it doesn't tune behavior, it *replaces the control law*. Leave it `true` unless your base can genuinely move sideways (mecanum, omni).

    **Common mistake:** leaving it `false` on a non-holonomic base "because the numbers looked fine in simulation" - the holonomic controller's look-ahead deviation vector can point in a direction the robot physically cannot execute, and the resulting commanded `Twist` (with a nonzero `linear.y`) will simply be silently unrealizable/ignored by a diff-drive base's low-level controller.

??? note "`bubble_velocity_multiplier` - default `2.0` - `getTwistDifferentialDrive()`"
    **Math meaning:** scales the current bubble's radius when computing the forward-driving linear velocity ceiling (`velocity_multiplier × 0.7 × bubble_radius × max_vel_lin × cos(angular_error)`).

    **Practical effect:** directly controls how strongly bubble size (i.e. local free space) throttles speed - a larger value lets the robot drive close to `max_vel_lin` even in moderately-sized bubbles; a smaller value keeps speed conservatively tied to how much open space is actually verified around the robot.

    **Recommended range:** 1.0 - 3.0. The radius in open space is limited by the `inflation_radius` of the costmap, so raise this value (or `inflation_radius`) if the robot stays below `max_vel_lin` there. See [Tuning Guide - robot is slow in open space](tuning-guide.md#robot-is-slow-in-open-space).

??? note "`rotation_threshold_multiplier` - default `1.0` - `getTwistDifferentialDrive()`"
    **Math meaning:** scales the angular-error threshold (derived from the next bubble's radius and distance) above which the robot switches from forward-driving to in-place rotation.

    **Practical effect:** higher values make the robot more willing to keep driving forward through moderate heading errors instead of stopping to rotate in place; lower values make it rotate in place more eagerly and more often.

    **Recommended range:** 0.5 - 2.0. Too low causes the "stop-and-rotate at every kink" behavior the elastic band was supposed to eliminate in the first place (see [Motivation](motivation.md)) - if you see that, raise this before touching anything else.

??? note "`disallow_hysteresis` - default `false` - `getTwistDifferentialDrive()`"
    **Math meaning:** disables the sticky "once I've committed to the final in-place rotation, stay committed even if I drift slightly back outside tolerance" behavior.

    **Practical effect:** with hysteresis (default), a robot that's just inside the goal tolerance and briefly nudged outside it (odometry noise, a small bump) won't flip back into forward-driving mode and abandon the rotation; disabling it makes goal-arrival state strictly re-evaluated every cycle.

    **Recommended range:** leave `false` unless you've observed the robot getting stuck oscillating between goal-approach states near the tolerance boundary.

## Elastic band optimizer parameters

These control [`EBandPlanner`](implementation/eband-planner.md) directly - the shape-optimization side, not the velocity-control side.

<a id="eband_min_relative_overlap"></a>
??? note "`eband_min_relative_overlap` - default `0.7`"
    **Math meaning:** $\eta$ in the [bubble connectivity test](mathematics.md#bubble-connectivity-overlap): bubbles must be closer than $\eta \times$ (sum of radii) to count as connected.

    **Practical effect:** directly controls both how many bubbles a band ends up with and how conservatively "connected" is verified - see [Tuning Guide - narrow corridors](tuning-guide.md#robot-cannot-pass-narrow-corridors), since this is one of the two parameters (with bubble expansion itself) that decide whether a band can thread a tight gap at all.

    **Recommended range:** 0.5 - 0.85. Lower unlocks narrower corridors at the cost of a less densely-verified band; higher gives stronger guarantees but can make an otherwise-passable narrow corridor look "broken" purely because bubbles can't overlap enough within it.

??? note "`eband_tiny_bubble_distance` - default `0.01` m - `calcInternalForces()`, `suppressTangentialForces()`"
    **Math meaning:** the threshold below which an inter-bubble distance is treated as "too small to divide by safely" - the internal-force term toward that neighbor is switched off rather than blowing up.

    **Practical effect:** essentially never needs tuning; it's a numerical-stability floor, not a behavioral knob. Only relevant if bubbles end up nearly coincident (e.g. from an extremely dense input plan).

    **Recommended range:** leave at default.

<a id="eband_tiny_bubble_expansion"></a>
??? note "`eband_tiny_bubble_expansion` - default `0.01` m - `fillGap()`, `applyForces()`, `calcExternalForces()`"
    **Math meaning:** the expansion below which a bubble is treated as "in collision" for the purposes of gap-filling and force computation (also floors the denominator in the external-force finite difference).

    **Practical effect:** this is a real behavioral knob, not just numerical safety - it's the threshold that decides whether a proposed bubble position "counts" as blocked. Set too high, the band will refuse positions that actually have a little usable clearance; set too low (near zero), you risk the external-force gradient's denominator becoming unstable right at the point it matters most.

    **Recommended range:** 0.01 - 0.05 m, scaled roughly to your costmap's resolution.

<a id="eband_internal_force_gain"></a>
??? note "`eband_internal_force_gain` - default `1.0` - `calcInternalForces()`"
    **Math meaning:** $k_i$, the gain on the unit-vector neighbor-pull sum - see [Mathematical Explanation - Internal force](mathematics.md#internal-force).

    **Practical effect:** the "how eager is the band to straighten itself" knob. Directly trades off against `eband_external_force_gain` - see [Tuning Guide - robot cuts corners](tuning-guide.md#robot-cuts-corners) and [Elastic Constant playground](playground/elastic-constant.md).

    **Recommended range:** 0.5 - 2.0, tuned jointly with `eband_external_force_gain` rather than in isolation - it's the *ratio* between the two that matters most, not either value alone.

<a id="eband_external_force_gain"></a>
??? note "`eband_external_force_gain` - default `2.0` - `calcExternalForces()`"
    **Math meaning:** $k_e$, the gain on the finite-difference obstacle-distance gradient - see [Mathematical Explanation - External force](mathematics.md#external-force).

    **Practical effect:** the "how strongly does the band avoid obstacles" knob. Too high relative to `eband_internal_force_gain` and the band hugs the *far* side of every corridor/doorway away from the nearest wall, sometimes overshooting into the opposite wall; too low and the band cuts corners or drifts uncomfortably close to obstacles.

    **Recommended range:** 1.0 - 4.0. See [Tuning Guide - robot hugs walls](tuning-guide.md#robot-hugs-walls) and the [Obstacle Repulsion playground](playground/obstacle-repulsion.md).

<a id="eband_obstacle_clearance"></a>
??? note "`eband_obstacle_clearance` - default `0.0` m (off) - `calcExternalForces()`"
    **Math meaning:** $c$ in the factor $\max(0, 1 - r/c)$ on the external force, where $r$ is the bubble radius: the distance from the obstacle to the *inscribed circle* of the robot, not to its center. The push is zero from $c$ on and grows steadily to its full strength at contact. With `0.0` the factor is always one.

    **Practical effect:** obstacles further away than this no longer move the band. Use it together with `eband_plan_force_gain` to stay on the global plan, see [Tuning Guide - robot deviates from global path](tuning-guide.md#robot-deviates-from-global-path).

    **Recommended range:** at least twice the difference between the circumscribed and the inscribed radius of the robot, because the bubbles do not know its corners. For example 0.3 for a robot of 0.38 m x 0.49 m.

    **Common mistake:** a clearance larger than what the costmap can show, which is the smaller one of `inflation_radius` minus the inscribed radius and $\ln(252)$ / `cost_scaling_factor`. The push then does not reach zero in free space next to the inflated area. A warning is printed when the parameters are set.

<a id="eband_plan_force_gain"></a>
??? note "`eband_plan_force_gain` - default `0.0` (off) - `addPlanForce()`"
    **Math meaning:** $k_p$ in a force of $k_p \, d / r$ towards the closest point on the segments of the global plan, at distance $d$ from a bubble of radius $r$. It is limited to $k_e \min(1, r/c)$, with the external gain $k_e$ and the clearance $c$, so it vanishes at an obstacle, where the push is strongest.

    **Practical effect:** pulls the band back to the plan. It needs `eband_obstacle_clearance`: without a clearance there is no pull. It works against `eband_internal_force_gain`, which cuts corners. The band does not settle exactly on the plan, but stays within about 1 to 3 cm of it in the simulation.

    **Recommended range:** 1.0 - 3.0, with `eband_internal_force_gain` at 0.5.

    **Common mistake:** setting it without `eband_obstacle_clearance`. It then has no effect.

<a id="num_iterations_eband_optimization"></a>
??? note "`num_iterations_eband_optimization` - default `3` - `optimizeBand()`"
    **Math meaning:** how many forward+backward sweeps ([The Optimization Loop](algorithm/optimization-loop.md)) run per control cycle.

    **Practical effect:** more iterations let the band settle closer to a genuine local force balance each cycle, at a roughly linear increase in per-cycle CPU cost. Because the band carries state between cycles (it isn't rebuilt from scratch), even the default of 3 is usually enough in steady state - but a fast-moving robot or a rapidly-changing costmap (new obstacles appearing) benefits from more iterations to catch up within a single cycle.

    **Recommended range:** 2 - 6. Raise this first if you see the band visibly "catching up" slowly after a sudden change rather than immediately.

<a id="eband_equilibrium_approx_max_recursion_depth"></a>
??? note "`eband_equilibrium_approx_max_recursion_depth` - default `4` - `moveApproximateEquilibrium()`"
    **Math meaning:** the recursion depth cap on the [bounded-bisection equilibrium search](mathematics.md#equilibrium-approximation-bounded-bisection) that kicks in when a bubble's move overshoots.

    **Practical effect:** higher values let an individual overshooting bubble converge closer to its true local equilibrium within one sweep, at the cost of extra force evaluations for that bubble; lower values accept a rougher position sooner.

    **Recommended range:** 3 - 6. Rarely needs changing; increase only if you specifically see individual bubbles oscillating visibly in the [Optimization Animation playground](playground/optimization-animation.md) without settling.

??? note "`eband_equilibrium_relative_overshoot` - default `0.75`"
    **Math meaning:** $\rho$ - how large the new (sign-flipped) force must be, relative to the force that caused the step, before it's treated as a "significant" overshoot worth bisecting for.

    **Practical effect:** lower values make the optimizer more eager to spend recursion refining borderline overshoots; higher values let more overshoot slide by uncorrected (accepted as "close enough").

    **Recommended range:** 0.5 - 0.9.

??? note "`eband_significant_force_lower_bound` - default `0.15`"
    **Math meaning:** $\sigma$ - the absolute force-magnitude floor below which an overshoot is ignored regardless of its relative size (avoids spending bisection recursion refining forces that are already essentially noise).

    **Practical effect:** mostly a numerical-noise floor; rarely worth changing unless you've also changed `eband_internal_force_gain`/`eband_external_force_gain` enough that the "typical" force magnitude in your setup is very different from the defaults' assumptions.

    **Recommended range:** 0.05 - 0.3, roughly scaled with your force gains.

<a id="costmap_weight"></a>
??? note "`costmap_weight` - default `10.0` - `updateInflationParameters()`"
    **Math meaning:** a fallback for $\gamma$, the exponential decay rate used to invert costmap cost back into a metric distance - see [Bubbles & the Bubble Chain](algorithm/bubbles.md#where-the-radius-comes-from) and [Mathematical Explanation - Bubble expansion](mathematics.md#bubble-expansion).

    **Practical effect:** none if the local costmap has an inflation layer, which is the normal case: $\gamma$ is then the layer's own `cost_scaling_factor`, read before each plan and command, so it also follows changes at runtime. A warning is printed once if `costmap_weight` has a different value and is ignored. It is only used for a costmap without an inflation layer.

    **Recommended range:** leave it at the default, unless something other than the inflation layer writes graded costs into your local costmap. Then set it to the decay rate of those costs.

    **Common mistake:** tuning this to "fix" band behavior near obstacles. Tune `cost_scaling_factor` and `inflation_radius` of the inflation layer instead.

<a id="allow_unknown"></a>
??? note "`allow_unknown` - default `false` - `setParameters()` (`unknown_is_blocked_`)"
    **Math meaning:** the bubble radius in a cell without information (`NO_INFORMATION`): $r = 0$, like an obstacle, with `false`; the free-space radius with `true`.

    **Practical effect:** by default, a plan through unknown space inside the local costmap is refused, and no command moves the footprint into unknown space. The space outside of the local costmap may be part of the plan in both cases, because the global plan normally leaves the window, but by default no command moves the robot into it. Without effect if the costmap does not track unknown space (`track_unknown_space`).

    **Recommended range:** `false`. Use `true` only if unknown cells are known to be harmless in your setup, for example blind spots of the sensors close to the robot.

    **Common mistake:** enabling `track_unknown_space` in a costmap which never clears the cells under or next to the robot, and then wondering why every plan is refused.

<a id="max_acceleration"></a>
??? note "`max_acceleration` - default `0.5` m/s² - `getBubbleTargetVel()`"
    **Math meaning:** $a_{\max}$ in the [braking-distance speed limit](mathematics.md#braking-distance-speed-limit) $v_{\max} = \sqrt{2 r a_{\max}}$.

    **Practical effect:** this is a *different* acceleration bound from `max_translational_acceleration` - it's specifically the deceleration assumption used to compute how fast the robot is allowed to go given the free space (bubble radius) ahead of it, used by **both** control modes (`max_translational_acceleration` limits the acceleration in holonomic mode only).

    **Recommended range:** set to your robot's real, honest maximum deceleration capability - overestimating this is a direct way to make the robot approach narrow bubbles too fast to actually stop in time.

## Visualization

??? note "`marker_lifetime` - default `0.5` s - `eband_visualization.cpp`, all `*ToMarker()` methods"
    **Math meaning:** the RViz marker `lifetime` field - how long a published marker stays visible before RViz expires it automatically.

    **Practical effect:** purely cosmetic - doesn't affect planning or control at all. Too short and markers can visibly flicker between publish cycles at low `ctrl_rate`; too long and stale bubble positions can linger on screen after the band has already moved on.

    **Recommended range:** 1.5-2x your actual publish period (i.e. roughly `1.5/ctrl_rate` to `2/ctrl_rate` seconds) is enough to avoid flicker without excessive staleness.

Next: [Tuning Guide](tuning-guide.md) - the same parameters above, but organized by *symptom* instead of by struct field.
