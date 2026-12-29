# Drone coordination library
## Developer brief · Loom's companion to JetSelect

**Build a reusable C++20 library that lets independently piloted spacecraft move together in 3D.** The caller supplies a snapshot, goals and maneuver limits. The library returns coordinated guidance for each free agent. The pilot decides how to execute it. Loom is the first customer.

[Integration contract](Integration.md) · [Acceptance tests](Acceptance.md) · [30-drone scene](school.json) · [Current flight hardware](hardware.json) · [JetSelect](https://github.com/plattegruber/jetselect)

### The first demo

Put a fixed camera well outside a group of 30 drones. They leave in a loose school, separate around an obstacle, regroup and settle at a destination. Run it again with a player-controlled craft crossing the route. I want to see a local response spread through the group. Distant drones should have little reason to react. The group should feel alive even when nobody is directing individual members.

The developer should be able to run the same scenario without graphics, inspect exactly why one drone changed course and reproduce a bad frame from a seed and tick. Start with a simple acceleration-limited host. Repeat with actual JetSelect-driven bodies before declaring the integration proven.

### Boundaries

| Owner | Decision |
|---|---|
| Host application | Supplies one coherent world snapshot, missions, allowed routes, keep-outs and priority. Owns time, physics, collisions, assets and gameplay. |
| Fleet manager in Loom | Knows individual drones, their permanent homes, their availability and temporary loans. Commits or declines jobs. |
| Swarm actor in Loom | Holds one group's intent, membership and attachment state. Applies library recommendations and requests physical actions from the host. |
| **This library** | Computes preferred motion, formation targets, traffic avoidance, slot assignments, rendezvous and diagnostics. It can propose a wait or a different approach. |
| Pilot and JetSelect | Select and execute one order per independent body per physics tick. JetSelect returns physical nozzle forces. The host integrates them once. |
| Optional assembly adapter | Describes a rigid payload with installed engines and maps solver output back to real drone nozzles. A separate target that depends on JetSelect. |

Keep the core useful to someone shipping a completely different simulator. It should have no dependency on Unreal, JetSelect, a renderer, an orbital model or Loom's data. Supply separate integration examples. The library does not decide who owns a drone, whether a fuel order is legitimate, which ship may lend inventory or when a mechanical lock closes.

### Work in three releases

#### A · Free flight and formation

This is the first independently useful release. Ship it before designing a universal docking system.

- **A1 — Group motion.** Support a solitary agent, an unstructured school, a loose escort relative to a moving leader and a formation defined by offsets in a moving frame. Allow 3D ingress, cruise, speed matching, stopping, holding relative position and return to a moving target. No global up vector or assumptions about a flight plane.
- **A2 — Membership.** Accept join, leave, split, merge and retarget events on tick boundaries. The host owns the grouping. Preserve stable agent IDs and unaffected assignments. Treat members of other groups as traffic. An agent without a group can still be moving, busy or unavailable.
- **A3 — Art direction.** Expose desired spacing, neighbor range, cohesion, alignment, formation stiffness, speed caps, response time and seeded variation. Supply loose and precise presets, with documented units and ranges. Decrease variation near a berth. Use persistent differences in behavior. Avoid random direction noise every tick, pulsing formations, unexplained synchronized turns and visible steering jitter on coasts.
- **A4 — Traffic.** Predict closest approach in 3D against cooperating agents, noncooperating traffic and static obstructions. Begin with spheres and compound sphere proxies. Honor clearance, closing speed, wake-up latency, acceleration, braking and turning limits. Allow different capabilities per drone. A player or a capital ship can take zero responsibility for avoidance. Never count on it yielding.
- **A5 — Reachability.** Choose among physically attainable maneuvers. Recheck any smoothed or clamped recommendation against conflicts. Use stable passing preferences and progress detection to prevent alternating sides or freezing forever. If no safe action exists, return the best bounded response, a reason and a request for host assistance. No teleportation, hidden impulses or invented braking authority.
- **A6 — Routing.** Follow host-supplied waypoints and corridors. Provide local detours around the reference sphere without hand-authored lanes. Report when a route requires a new global plan. A general maze solver, orbital transfers and fleet-wide route reservations are outside A.

#### B · Rendezvous and assignment

- Accept moving targets with a local slot pose, staging offset, permitted approach axis, speed limits, capture tolerances and occupancy. Support asymmetric agent eligibility and unavailable slots. All placement is genuinely 3D.
- Recommend a one-to-one match. Prefer feasible arrival time, short safe approaches and continuity over repeated nearest-slot reassignment. Allow pinned matches. Return unmatched IDs and reasons. An infeasible mandatory set cannot be reported ready.
- Progress from free motion to staged approach, alignment, velocity matching, final approach and a **ready-to-latch** recommendation. Hold outside an occupied corridor. Support withdrawal and return if the host cancels an unlocked approach.
- Track the actual moving shoe and socket, including rotation-induced velocity. A host lock acknowledgement ends individual guidance. Locked drones continue to exist as parts of their owner's collision geometry.
- Start with supplied sockets, dynamically assigned. Continuous surface selection, gimbal optimization and automatic search for the best attachment geometry are later experiments.

#### C · Optional propulsion assembly adapter

Once drones lock to a load, the load's pilot flies the assembly. No flocking rule should steer an installed engine. Build a small reusable adapter around that handoff and demonstrate it with the provided cassette. See the [control table and ownership transitions](Integration.md#one-controller-per-body).

### Algorithm choice

The implementation is open. A promising starting point is [Reynolds' flocking model](https://www.red3d.com/cwr/boids/) for preferred motion, [ORCA](https://gamma.cs.unc.edu/ORCA/) for reciprocal encounters and [acceleration-velocity obstacles](https://gamma.cs.unc.edu/AVO/) for limited acceleration. Any safety claim must state its assumptions and be tested against realized trajectories. A collision-free preferred velocity can still demand an impossible maneuver.

### Delivery

1. Standalone CMake target, documented C++20 public headers, build and test commands for MSVC on Windows and at least one Linux compiler. No required external runtime service. Record the license and provenance of any incorporated code.
2. A headless example and regression runner using the included cases. An inexpensive reference controller is fine for development. Include a separate JetSelect example with a pinned revision and execution feedback. Let the consumer supply JetSelect.
3. A minimal Unreal 5.9 integration example or plugin wrapper after the core works. Show bulk snapshot ingestion, one fixed-step update for all groups, conversion to pilot orders and optional debug drawing. Keep the engine boundary thin.
4. Replayable traces, a benchmark report and short guidance for tuning or diagnosing a stuck group. List assumptions, unsupported cases and performance limits. No cinematic assets required.

**First review request** — bring the 30-drone headless run, a fixed-view playback or trajectory plot, and one reproducible difficult encounter. Show what the weakest drone actually did. We can review that before committing to a larger API.

The ownership rules and propulsion modes are agreed Loom behavior. The API spelling, algorithm, example sizes, timing budgets and tolerances below are proposed engineering targets. Adjust with evidence and record the rationale.
