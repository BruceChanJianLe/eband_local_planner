# Motivation

## The problem with following a discrete path literally

A global planner (e.g. nav2's `NavFn` or `Smac Planner`) typically outputs a path as a list of poses - often one every few centimeters along a grid-search result, or a handful of waypoints from a sampling-based planner. Either way, it's **discrete and geometric**: it says nothing about how fast the robot should be going, and it was computed against a map that is already slightly stale by the time the robot gets there.

If you naively made the robot drive to waypoint 1, stop, rotate to face waypoint 2, drive to it, stop, rotate again, and so on:

- **Every kink becomes a stop-rotate-go event.** Real paths from grid-based planners are full of small kinks (a byproduct of 8-connected grid search), so the robot would look like it's constantly hesitating.
- **The path assumes a point robot on a perfect map.** It doesn't know the robot's actual footprint, so it might graze corners that were fine for a 1-cell-wide search but not for a 40cm-wide chassis.
- **It cannot react.** If a person walks into the corridor after the global plan was computed, "drive to waypoint N" has no mechanism to notice or avoid them - the local costmap sees it, but the raw path doesn't.
- **It's not smooth.** Waypoint-to-waypoint pursuit produces piecewise-linear motion: the robot corrects heading in sharp discrete jumps rather than a continuous curve, which is both uncomfortable and hard on the drivetrain.

What you actually want is a *local* representation of the path that:

1. stays anchored to the global plan's overall route (so the robot doesn't wander off and re-solve global planning itself),
2. is smooth rather than piecewise-linear,
3. automatically deforms away from obstacles the global planner didn't know about,
4. can be cheaply re-computed every control cycle as new sensor data comes in.

## The intuition: think of the path as a physical band

Imagine the raw global path is a piece of elastic threaded through the free space of the environment, pinned at the two ends (start and goal). Now imagine two things happening to that band simultaneously:

- **Tension**, like a rubber band, constantly trying to pull the band taut - straightening out any unnecessary kinks or wiggles.
- **Repulsion** from every obstacle, like a magnetic field pushing the band away from walls and clutter, strongest right up against an obstacle and fading out with distance.

Let go, and the band settles into equilibrium: the straightest path that still keeps a comfortable margin from every obstacle it passes. That's the whole idea. It's not a search algorithm exploring alternative routes - it's a *local relaxation* of the specific path the global planner already gave you, into something smoother and safer.

```mermaid
flowchart LR
    subgraph "Before: raw global path"
    A1((start)) --- A2((·)) --- A3((·)) --- A4((·)) --- A5((goal))
    end
```

The raw path (dots above) hugs a corner tightly and has small kinks at every grid step. After relaxation, the same path becomes a single smooth curve that leans away from the corner and cuts out the kinks - without ever leaving the general corridor the global planner chose.

This is exactly the **Elastic Band** concept (Quinlan & Khatib, 1993): represent the path not as a static list of points, but as a chain of overlapping free-space "bubbles," connected by internal (tension) and external (repulsion) forces, and let those forces locally deform the band every cycle. The next page, [The Elastic Band Algorithm](algorithm/index.md), builds this up piece by piece: what a bubble actually is, how its size is computed, and exactly how those two forces are calculated and applied.
