# Known issues and roadmap

OpenAisle is a simulation and research project. This page lists what doesn't work yet, so you know what
to expect and where help is most useful. Contributions to any of these are welcome; see
[CONTRIBUTING.md](../CONTRIBUTING.md).

## Status

In the latest single-robot test on the default store, two orders (orange juice, soup, pasta and tea)
were picked and placed at the first attempt, every item reached the dispatch counter in the tote, and
three of the four picks left their shelf untouched. Unattended four-robot runs are less reliable; the
issues below are what stops them.

## Manipulation

- **Neighbouring items can be nudged.** Occasionally a pick drags the item next to the target along the
  shelf (one tea box moved about 11 cm in the last test). The cause isn't confirmed yet.
- **Touching cans seen from an oblique viewpoint merge** into one shape in the depth image. The pick
  re-observes from other viewpoints, and after two failed attempts skips the item and marks the order
  partial.
- **Collision checking is approximate.** Arm moves are checked with sampled points on the arm, the tools
  and a held item against simple shapes for the robot body, the tote and the racks. Straight tool paths
  into a cubby are not checked against the shelf's items.
- **Grasps are simulated.** A grasp is a runtime fixed joint after verified contact; there is no suction
  or friction physics behind it.
- **Picking from restocking bins is unreliable**, so automatic replenishment is off by default.

## Navigation and traffic

- **No rear sensing.** Reversing out of a lane relies on the planned path; a robot turned towards a rack
  can reverse into it.
- **Traffic.** Single-lane aisles are reserved and cross aisles carry keep-right two-way traffic, but a
  robot waiting for an aisle can still park on another robot's route. After three blocked navigation
  attempts a task waits for an operator.
- **Localisation assumes the store matches its plan map.** SLAM-built maps (`map_source:=slam`) and AMCL in
  the full stack are not verified.

## Stacks and tooling

- **`stack:=full`** (Nav2 and MoveIt per robot) does not start cleanly: Nav2 reports
  `No critics defined for FollowPath`.
- **Cancelling** an in-progress pick or place isn't supported; the engine refuses to abort mid-grasp.
- **Four robots run at about half real time** on a laptop.

## Roadmap

1. Find and fix the neighbour-nudging during picks; add a shelf-disturbance check to the simulation
   tests.
2. Collision checking of the final approach into the cubby against detected neighbouring items.
3. Map-based checks before reversing.
4. Traffic: staging spots that never sit on another robot's route; deadlock detection.
5. A working full stack (Nav2 and MoveIt configuration).
6. A reliable unattended four-robot, four-order run as a regression test.
