# The Elastic Band Algorithm - Overview

This page gives you the whole picture at a low zoom level; the next three pages ([Bubbles & the Bubble Chain](bubbles.md), [Internal & External Forces](forces.md), [The Optimization Loop](optimization-loop.md)) each go deep on one piece. Nothing here assumes you've read a robotics paper before.

## The core idea, restated as an algorithm

[Motivation](../motivation.md) introduced the physical picture: a rubber band pinned at the start and goal, pulled taut by tension and pushed away from obstacles by repulsion. To actually compute this on a robot, three things need concrete definitions:

1. **How do you represent "the band" in a computer?** → as a **bubble chain**.
2. **How do you measure "how far from an obstacle" cheaply, thousands of times per second?** → each bubble carries its own **expansion** (free-space radius), read once from the costmap.
3. **How do you actually move the band toward equilibrium?** → an **optimization loop** that computes forces and nudges bubbles, repeated a handful of times per control cycle.

## 1. The bubble

A **bubble** is nothing more than a pose (position + heading) and a single number: how much free space surrounds that pose before you'd hit anything. Picture inflating a balloon centered on the robot's path until its edge just touches the nearest obstacle - that balloon's radius is the bubble's **expansion**.

```mermaid
flowchart LR
    subgraph "One bubble"
    C(("center pose")) -.->|"expansion r"| E["edge, touching nearest obstacle"]
    end
```

Crucially, the expansion isn't drawn from a shape database - it's read directly from the costmap: the planner asks "what does the costmap say the distance-to-obstacle is at this cell?" and uses that as the radius. See [Bubbles & the Bubble Chain](bubbles.md) for exactly how that lookup works, and [Mathematical Explanation](../mathematics.md#bubble-expansion) for the formula.

## 2. The bubble chain (the "band")

A single path is represented as a **sequence of bubbles**, each one overlapping the next by a required margin. Overlap matters because it's what makes the chain *connected* - if two neighboring bubbles pull apart far enough that they stop overlapping, there could be a gap in free space between them that isn't actually verified as obstacle-free, so the planner inserts a new bubble in the gap (or fails, if it discovers an obstacle sitting in that gap - see [Convergence and failure](#convergence-and-when-it-fails) below).

```mermaid
flowchart LR
    B0(("start")) --- B1((" ")) --- B2((" ")) --- B3((" ")) --- B4(("goal"))
```

Each circle above isn't just a point - it's a bubble with its own radius, and adjacent bubbles must overlap by a configurable fraction of their combined size (`eband_min_relative_overlap`, default 70%) to count as connected.

## 3. Two forces, pulling in opposite directions

Every *interior* bubble (not the first or last - those are pinned to the robot's current pose and the goal) has a net force acting on it, made of two components:

- **Internal force** - pulls the bubble toward the midpoint of its two neighbors. This is the "tension" from [Motivation](../motivation.md): it's what straightens out unnecessary wiggles.
- **External force** - pushes the bubble away from whichever obstacle is closest, everywhere in the inflated area, and vanishes once comfortably far from any obstacle.

```mermaid
flowchart TB
    Prev(("prev bubble")) -->|"pulls toward"| Curr(("this bubble"))
    Next(("next bubble")) -->|"pulls toward"| Curr
    Obs["nearby obstacle"] -->|"pushes away"| Curr
```

An optional third force pulls the band [back to the global plan](forces.md#plan-force-back-to-the-route-optional). It is off by default.

These forces are computed for every interior bubble, added together, and - after removing the part of the force that would just slide the bubble *along* the path direction (which wouldn't change the path's shape at all) - used to nudge the bubble to a new position. See [Internal & External Forces](forces.md) for the intuition and [Mathematical Explanation](../mathematics.md) for the exact formulas.

## 4. The optimization loop

Nudging every bubble once isn't enough - moving one bubble changes the forces on its neighbors. So the planner sweeps across the whole chain **forward, then backward**, and repeats that sweep a small, fixed number of times per control cycle (`num_iterations_eband_optimization`, default 3). After every sweep it also re-checks that all bubbles are still connected, closing any gaps that opened up.

```mermaid
flowchart LR
    Start["Costmap update /<br/>new robot pose"] --> Refine["Refine band<br/>(close gaps, drop redundant bubbles)"]
    Refine --> Sweep["One sweep: forward + backward<br/>through interior bubbles"]
    Sweep --> Check{"More iterations<br/>remaining?"}
    Check -- yes --> Refine
    Check -- no --> Done["Band ready for the<br/>trajectory controller"]
```

This is deliberately *not* run to full mathematical convergence - it's a fixed, small number of relaxation passes, cheap enough to repeat every control cycle (10-20 Hz) as the robot moves and the costmap updates. See [The Optimization Loop](optimization-loop.md) for exactly what happens inside each sweep, including the adaptive step size and the bisection-style "equilibrium approximation" used when a bubble overshoots.

## Convergence - and when it fails

Because this is a fixed number of passes rather than a solve-to-convergence loop, "convergence" here means something more modest than in a general optimizer: after 3 sweeps, has the band settled into a reasonably smooth, obstacle-clear shape? In practice, yes, for paths that aren't pathologically tight - because each bubble only needs to find a local balance with its immediate neighbors, and that balance is re-approximated (via a bisection search, not a single blind step) whenever a move overshoots.

The band can also **fail outright** rather than converge poorly: if a bubble's own position turns out to be in collision, if a gap between two bubbles can't be closed because there's a literal obstacle sitting between them, or if the footprint of the robot collides somewhere along the band, the whole optimization is aborted and the plugin reports a failed control cycle (`nav2_core::NoValidControl`) so nav2's recovery behaviors and the global planner get a chance to produce a better path. This is covered in depth, with the exact code paths, in [Common Failure Cases](../failure-cases.md).

## Try it yourself

Reading formulas only gets you so far - the [Interactive Playground](../playground/index.md) runs this exact algorithm (bubble expansion, internal/external forces, sweeps) in your browser. Start with [Bubble Radius](../playground/bubble-radius.md) and [Internal Force](../playground/internal-force.md) to build intuition before diving into the math.

Next: [Bubbles & the Bubble Chain](bubbles.md).
