# `EBandTrajectoryCtrl`

Source: `include/eband_local_planner/eband_trajectory_controller.hpp`, `src/eband_trajectory_controller.cpp` (897 lines).

The elastic band itself ([`EBandPlanner`](eband-planner.md)) only ever produces *shape* - a chain of bubbles with no notion of speed or timing. `EBandTrajectoryCtrl` is the layer that turns that shape into an actual `geometry_msgs/Twist` for this control cycle. It implements **two entirely different control laws**, selected by the `differential_drive` parameter (`differential_drive_hack_` internally).

## Differential-drive mode (default)

`getTwistDifferentialDrive()` (`170-343`) is a heuristic, case-based **proportional controller** - no virtual-mass dynamics here. Every call falls into one of three cases:

```mermaid
flowchart TD
    Start["getTwistDifferentialDrive()"] --> Goal{"Close enough to<br/>the final goal bubble?<br/>(with hysteresis)"}
    Goal -- yes --> Rotate["Final in-place rotation:<br/>angular P-control to goal yaw,<br/>zero linear velocity"]
    Goal -- no --> Angle{"Angular error to<br/>next bubble exceeds<br/>threshold?"}
    Angle -- yes --> InPlace["Rotate in place toward<br/>next bubble, zero linear velocity"]
    Angle -- no --> Drive["Drive forward:<br/>linear velocity from bubble radius,<br/>de-rated by cos(angular error);<br/>angular velocity by P-control"]
```

1. **Goal check.** Computes the pose difference between the robot (bubble 0) and the goal (last bubble) in the robot's own frame. If within `0.6 × xy_goal_tolerance` (or already in this state - sticky hysteresis unless `disallow_hysteresis` is set), it commits to a final in-place rotation: proportional control (`k_prop`) on the remaining yaw error, floored at `min_in_place_vel_th`, capped at `max_vel_th`. Once yaw is within `yaw_goal_tolerance`, it reports `goal_reached = true`.
2. **In-place rotation toward the next bubble.** If the angular error to the next bubble exceeds a threshold derived from that bubble's own radius (`rotation_threshold_multiplier × atan2(0.7 × next_bubble_radius, distance_to_it)`), the robot rotates in place - zero linear velocity, proportional angular velocity.
3. **Forward driving.** Otherwise: linear velocity is `bubble_velocity_multiplier × (0.7 × current_bubble_radius) × max_vel_lin × cos(angular_error)` (the cosine term de-rates speed while the heading is still off), clamped to `[min_vel_lin, max_vel_lin]`; angular velocity is plain proportional control. Within 0.75m of the goal, `max_vel_lin` is additionally halved (or capped at 0.15) as a goal-approach slowdown.

Every numeric knob here is a real parameter - see [Parameter Reference](../parameters.md) for `k_prop`, `bubble_velocity_multiplier`, `rotation_threshold_multiplier`, `disallow_hysteresis`, and the goal-tolerance pair.

## Holonomic mode (`differential_drive: false`)

`getTwist()` (`346-686`) is the literal **virtual-mass spring-damper feedforward controller** described in [Mathematical Explanation](../mathematics.md#the-trajectory-controllers-control-law-holonomic-mode) (citing Khatib, 1986). The steps:

1. **Look-ahead point.** Compute `control_deviation`: the vector from the robot toward a point at radius `0.7 × current_bubble_radius` ahead along the band's polyline - handling the geometry for whether that look-ahead point falls within the current bubble-to-next segment, exactly at the boundary, or (via a cosine-rule intersection) further out along the segment after that.
2. **Heading correction override.** If still more than `rotation_correction_threshold` from the goal, the angular component of `control_deviation` is replaced by a direct proportional heading-alignment term, and the translational component is de-rated while turning sharply (`trans_mult = max(0.01, 1 - |angular_vel| / max_vel_th)`).
3. **Equilibrium velocity**: $\vec{v}_{\text{desired}} = (k_p / k_\nu) \cdot \vec{e}$.
4. Clamp to the [braking-distance speed limit](../mathematics.md#braking-distance-speed-limit) from `getBubbleTargetVel()` (below), then to `max_vel_lin`/`max_vel_th`.
5. **Virtual-mass acceleration**: $\vec{a} = (k_\nu / m)(\vec{v}_{\text{desired}} - \vec{v}_{\text{current}})$, clamped to `max_translational_acceleration`/`max_rotational_acceleration`.
6. **Euler integration**: `last_vel_ += a / ctrl_rate`, then passed through `limitTwist()` and transformed into the robot's body frame.

## `getBubbleTargetVel` - the braking-distance recursion

`getBubbleTargetVel()` (`689-746`) computes, for a given bubble, the fastest speed the robot could be going and still stop within that bubble's free space: $v_{\max} = \sqrt{2 \cdot r \cdot a_{\max}}$ (`max_acceleration`). If the *next* bubble's center is still inside the current bubble's radius (the band is locally tight), it recurses into the next bubble's own limit and adds a braking margin on top - so the speed limit accounts for upcoming narrowing, not just the bubble the robot happens to be in right now. See [Mathematical Explanation - Braking-distance speed limit](../mathematics.md#braking-distance-speed-limit).

## `limitTwist` - the final safety clamp

`limitTwist()` (`841-894`) enforces, in order: overall linear speed ceiling (scaling angular proportionally to "keep the relationship" between them), a minimum linear speed floor, an angular speed ceiling (scaling linear proportionally), a minimum angular speed floor, and - if the commanded linear speed is below `in_place_trans_vel` - treats the command as "wants to rotate in place" and zeroes the linear components entirely while enforcing `min_in_place_vel_th` on the angular component.

!!! note "Fixed bug: division by zero on a genuine zero-translation command"
    The minimum-linear-speed enforcement used to unconditionally compute `min_vel_lin / lin_speed` - including when `lin_speed` was exactly `0.0` (a perfectly valid "please just rotate in place" command), producing `inf`/`nan` that then corrupted the twist. The fix guards that division behind `lin_speed > 1e-9`, so a genuine zero-translation command now correctly stays zero. See [Common Failure Cases](../failure-cases.md).

## Two frame-difference helpers, two different purposes

`getFrame1ToFrame2InRefFrame()` and `getFrame1ToFrame2InRefFrameNew()` look almost identical but serve the two different control modes: the "old" version (used by holonomic `getTwist`/`getBubbleTargetVel`) rotates both frames into the reference frame *before* differencing them and keeps the destination bubble's own orientation; the "New" version (used exclusively by `getTwistDifferentialDrive`) differences positions first and derives the angular component from the *direction of travel* (`atan2` of the position delta) rather than the destination's stored orientation - appropriate for a differential-drive robot, which cares about which way it needs to point to drive somewhere, not the target bubble's arbitrary heading.

Next: [`EBandPlannerROS`](ros-wrapper.md) - the nav2 plugin boundary that drives both of the classes covered so far.
