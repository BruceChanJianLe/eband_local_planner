# Bubbles & the Bubble Chain

## The `Bubble` type

In code, a bubble is almost insultingly simple (`conversions_and_types.hpp:68-72`):

```cpp
struct Bubble
{
  geometry_msgs::msg::PoseStamped center;
  double expansion;
};
```

That's it - a pose, and a radius. There's no velocity, no curvature, no timing information stored per bubble; those all get derived later by the trajectory controller (see [EBandTrajectoryCtrl](../implementation/trajectory-controller.md)). The band itself (`std::vector<Bubble>`) only ever describes *shape*.

## Where the radius comes from

The expansion isn't a fixed robot-size constant - it's a **per-pose measurement of local free space**, recomputed from the costmap every time a bubble is created or moved. That happens in `calcObstacleKinematicDistance()` (`eband_local_planner.cpp:2096-2157`):

1. Convert the bubble's `(x, y)` into a costmap cell.
2. Read that cell's cost.
3. Convert the cost back into a metric distance.

That third step is the interesting one. Costmaps don't store "distance to nearest obstacle" directly - the inflation layer stores an **exponentially decaying cost** as you move away from an obstacle:

```
cost = (max_cost - 1) * exp(-cost_scaling_factor * (distance - inscribed_radius))
```

`calcObstacleKinematicDistance()` runs that formula **backwards**: given the cost the costmap already computed, it recovers the distance that must have produced it. The practical upshot (see [Mathematical Explanation](../mathematics.md#bubble-expansion) for the full derivation): the bubble's radius is approximately *"how far this point is from the nearest obstacle, capped at wherever the costmap's inflation region ends."* Two special cases short-circuit the log math entirely: a lethal or inscribed-obstacle cost, and by default also unknown space ([`allow_unknown`](../parameters.md#allow_unknown)), immediately means `distance = 0` (bubble has no free space at all - this pose is in collision), and free space (`cost == 0`) is floored at a nominal cost of 1 to avoid an undefined `log(0)`. The result is limited to `inflation_radius` minus the inscribed radius of the robot, the free distance which the costmap proves.

!!! note "The decay rate comes from the inflation layer"
    The inversion needs the `cost_scaling_factor` the costmap was inflated with. It is read from the inflation layer of the local costmap, together with `inflation_radius`. The parameter [`costmap_weight`](../parameters.md#costmap_weight) is only used for a costmap without an inflation layer.

!!! note "A bubble says nothing about the corners of the robot"
    The radius covers the inscribed circle of the robot only. The full footprint is checked separately, see [Footprint checks](../implementation/eband-planner.md#footprint-checks).

## Radius as "how far can I safely be nudged"

The reason the expansion matters so much (beyond just "how big to draw the circle") is that it's reused as the **step size** during optimization (see [The Optimization Loop](optimization-loop.md)) - a bubble sitting in wide open space is allowed to move further per iteration than one squeezed near a wall. It's also what the [trajectory controller](../implementation/trajectory-controller.md) uses to decide how fast the robot is allowed to go through that part of the band (bigger bubble → more room → higher speed ceiling).

## From a path to a bubble chain

`EBandPlanner::convertPlanToBand()` (`eband_local_planner.cpp:2162-2217`) is the entry point: it takes the raw `nav_msgs/Path`-style list of poses from the global planner, and for every pose computes a bubble (pose unchanged, expansion computed as above). If *any* pose in the input plan turns out to have zero expansion - i.e. the global plan itself passes through a cell the local costmap considers occupied - the whole conversion fails immediately. This is deliberate: the elastic band never tries to "fix" a plan that starts in collision; it reports failure so nav2 can try replanning instead ([Common Failure Cases](../failure-cases.md) covers this in more depth).

## What makes two bubbles "connected"

A raw list of bubbles, one per input waypoint, usually isn't dense enough on its own - global plans can have long straight segments with sparse waypoints, or short ones with tightly-packed waypoints. The band needs a consistent notion of *"is this chain actually gap-free?"*, and that's the **overlap test**, `checkOverlap()` (`eband_local_planner.cpp:1995-2020`):

```cpp
distance = calcBubbleDistance(bubble1, bubble2);   // straight-line, x/y only
overlapping = distance < min_bubble_overlap_ * (bubble1.expansion + bubble2.expansion);
```

`min_bubble_overlap_` is the `eband_min_relative_overlap` parameter, default **0.7**. In plain language: *two bubbles count as connected only if their centers are closer together than 70% of their combined radii* - meaning they need to overlap by roughly 30% of their combined size, not merely touch at the edges. A higher value demands more overlap (denser, more conservatively-verified bubbles, more computation); a lower value allows sparser bubbles (cheaper, but a thinner slice of verified free space between them).

!!! note "Why only x/y, not orientation?"
    An earlier version of this check also factored in the *orientation* difference between bubbles, but that was removed (see the project's changelog) - there wasn't a good justification for why heading should affect whether two positions are "connected" in free space, and the extra term was just adding noise to the check.

## Filling gaps

When `refineBand()` (`eband_local_planner.cpp:737-776`) finds two adjacent bubbles that fail the overlap test, it doesn't just declare failure - it tries to **bisect the gap**. `fillGap()` (`eband_local_planner.cpp:942-1083`) interpolates a new bubble exactly at the midpoint between the two (position-wise: simple averaging; heading-wise: the geodesic midpoint angle), computes *its* expansion from the costmap, and recurses into the two half-gaps this creates - left-to-midpoint and midpoint-to-right - until every adjacent pair overlaps.

```mermaid
flowchart TB
    A(("bubble A")) -.->|"gap - not connected"| B(("bubble B"))
    A --- M(("interpolated<br/>midpoint")) --- B
```

If, at some point, the interpolated midpoint's expansion comes back essentially zero (`eband_tiny_bubble_expansion`, default 0.01) - meaning there's a literal obstacle sitting on the straight line between the two bubbles - the recursion gives up and the whole band is declared **broken**. This is one of the few ways the elastic band fails hard rather than degrading gracefully; see [Common Failure Cases](../failure-cases.md#band-snapping-band-breaking).

`refineBand()` also does the opposite cleanup: if three consecutive bubbles turn out to be redundant (the outer two already overlap directly, making the middle one unnecessary verification), the middle bubble is dropped. This keeps the band from accumulating an ever-growing number of bubbles as it gets refined every cycle.

Next: [Internal & External Forces](forces.md) - how the band actually gets nudged around, not just verified.
