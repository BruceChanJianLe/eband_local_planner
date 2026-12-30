# Internal & External Forces

Every interior bubble in the band (not the first or last - those are pinned to the robot's current pose and the goal) has a net force computed for it every optimization pass. That force has two components, computed independently and then added together. A third one, which pulls the band back to the global plan, is off by default.

## Internal force - "straighten out"

Picture a bubble with two neighbors, one on each side along the path. The internal force pulls it toward both of them at once:

```mermaid
flowchart LR
    Prev(("bubble i-1")) -->|"pull"| Curr(("bubble i"))
    Next(("bubble i+1")) -->|"pull"| Curr
```

If bubble *i* is sitting exactly at the midpoint of its two neighbors, the two pulls cancel and the internal force is zero - the local segment is already straight. If it's off to one side (a kink), the two pulls don't cancel, and the net force nudges it back toward the midpoint. Repeated over the whole chain, this is exactly what "tension in a rubber band" looks like: any local zig-zag gets ironed out.

The one detail worth calling out (covered precisely in [Mathematical Explanation](../mathematics.md#internal-force)): the pull toward each neighbor is **normalized to a fixed strength**, scaled only by the `eband_internal_force_gain` parameter - a neighbor twice as far away doesn't pull twice as hard. This keeps the tension term well-behaved regardless of how sparse or dense the bubbles along that stretch happen to be.

## External force - "stay away from obstacles"

The external force pushes a bubble away from whatever obstacle is closest to it, everywhere in the inflated area:

```mermaid
flowchart LR
    Obs["Obstacle"] -->|"push"| B1(("bubble in the<br/>inflated area"))
    Obs -.->|"no push"| B2(("bubble far<br/>outside of it"))
```

Mechanically, this is computed as a **gradient**: the planner samples the distance-to-obstacle field at the bubble's own edges (a little to the left, a little to the right, a little up, a little down - using the bubble's *own current expansion* as the sample offset) and pushes toward whichever direction the distance is *increasing* fastest. The field is a distance in metres, so beside a wall its slope is about one everywhere in the inflated area: the push at the edge of that area is about as strong as right beside the wall. Because the samples are one bubble radius away from the center, it even starts a little outside. Far from anything the field is flat and there is no push.

The strength of this whole effect scales with `eband_external_force_gain`.

With `eband_obstacle_clearance` set, the push is multiplied with a factor which is zero while the obstacle is at least that far away from the inscribed circle of the robot, and grows steadily to one at contact.

!!! note "Known limitation: force isn't continuous at the edge of the influence region"
    A costmap's inflation layer only decays cost out to a finite radius - beyond that, cost (and therefore the recovered "distance") is treated as flat/maximal. The external-force gradient computation doesn't specially correct for the fact that the field has a sharp edge there, so a bubble sitting exactly at that boundary can see a small discontinuity in force rather than a perfectly smooth fade-out. It's a known, TODO-flagged approximation in the original algorithm, not something this ROS2 port introduced - in practice the band moves away until it leaves the inflated area, which `eband_obstacle_clearance` avoids. You can see this discontinuity directly in the [Obstacle Repulsion](../playground/obstacle-repulsion.md) demo.

## Plan force - "back to the route" (optional)

After the band has been made from the global plan, the two forces above no longer know the plan. With `eband_plan_force_gain` and `eband_obstacle_clearance` above zero, every bubble is also pulled towards the closest point on the segments of the plan which is in use. The pull grows with the distance to the plan, and its limit gets lower the closer an obstacle is, so close to an obstacle the push wins. See the [Parameter Reference](../parameters.md#eband_plan_force_gain) for the formula.

## Combining and filtering the forces

The internal and external forces, and the plan force if it is used, are simply added together (superposition) to get a bubble's total force. But there's one more step before that force is allowed to actually move the bubble: **tangential suppression**.

```mermaid
flowchart LR
    F["Total force<br/>(all of the above)"] --> Split{"Decompose relative<br/>to band direction"}
    Split --> Tang["Component along the band<br/>(discarded)"]
    Split --> Perp["Component perpendicular<br/>to the band (kept)"]
```

Any part of the force that points *along* the direction from the previous bubble to the next one doesn't actually change the path's shape - it would just slide the bubble forward or backward along a path that already exists. Only the part of the force perpendicular to the local path direction is kept. This is what stops the optimizer from doing pointless work (bubbles sliding along the band without the band's geometry changing) and keeps the optimization focused on the thing that matters: deforming the path's shape away from straight-line-plus-noise toward straight-line-minus-obstacles.

## Seeing it live

Static descriptions of "a force that pushes and a force that pulls" only go so far - the [Internal Force](../playground/internal-force.md) and [Obstacle Repulsion](../playground/obstacle-repulsion.md) playground demos let you drag the sliders for `eband_internal_force_gain` and `eband_external_force_gain` independently and watch the band visibly tighten or bow away from an obstacle in real time, using the same force formulas described here.

Next: [The Optimization Loop](optimization-loop.md) - how these per-bubble forces actually get turned into movement, iteration after iteration.
