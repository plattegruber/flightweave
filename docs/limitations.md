# Known limitations

Read this before you build on flightweave. It lists what each safety claim rests on, what the
library does not do, what it costs, and where it is known to be weak. Measured numbers come from
a simulator, not from a game. When something here is fixed or a new limit turns up, change this
page in the same commit. The full list of risks, with the flights behind each, is section 12 of
[design.md](design.md#12-known-risks).

## The short version

1. **It has flown one scene per case, with one seed, in one simulator.** Every acceptance case
   passes. None has been flown in a game, and release A has no second scene to compare with.
2. **A crowded school of 86 or more can leave a few members stranded** short of their berths.
   They keep their clearance, stop, report `Blocked` and ask for help. Not fixed.
3. **It is too slow for 84 agents at the provisional target.** 2 ms p95 was the target; 4.0 ms was
   measured when the agents hardly interact and 15.1 ms when they do.
4. **The safety claim holds among your own drones, not against traffic.** Against anything that
   does not cooperate there is prediction, and a report when prediction fails.
5. **The library believes what you tell it.** An `Ability` that promises more than the body has,
   or a pilot that does not follow the reference, breaks the claim. Both are reported when they
   show, and not prevented.
6. **A pilot must brake when its order runs out.** That branch is the safety net for a late or
   rejected tick.
7. **Low ids do more of the dodging.** Deterministic, stable, and visibly asymmetric.
8. **The Unreal example's engine-facing half has never been compiled here.**
9. **Release B and C do not exist.** No rendezvous, no slot assignment, no assembly adapter.

## What the safety claim is, and what it assumes

**The claim.** At every committed tick, each guided drone holds a manoeuvre it has already
checked: finish the present order, then brake to its group's rest velocity. Those manoeuvres keep
the required gap from each other, and from every obstacle at rest in that frame, for all time. So
if coordination stops at any moment, the drones of a group come to rest without losing clearance
to each other or to those obstacles.

The required gap between two guided drones is `min_surface_gap` plus one `tracking_tolerance`
each: 1.5 m at the surface with the defaults.

**It rests on six assumptions. Each is necessary.**

| # | Assumption | If it fails |
|---|---|---|
| 1 | Every cooperating agent of the region is in the same snapshot and the same `step()` | Two groups stepped separately do not see each other. Nothing reports it |
| 2 | Pilots follow the reference motion within `tracking_tolerance` (0.25 m), never exceed `acceleration_cap`, and execute the expiry branch | The agent is derated (`LimitedAuthority`); if separation is lost, `UnavoidableConflict` |
| 3 | `Ability` is truthful and conservative, latency included | See [Wrong mass and weak thrusters](#wrong-mass-and-weak-thrusters) |
| 4 | Obstacles keep their stated velocity. Proxies cover the hulls. A body with a compound proxy keeps the attitude of the snapshot over a prediction | A hull outside its proxy is not seen |
| 5 | The state at a fresh start is separable: brake-outs from the initial state are clear | `UnavoidableConflict` on the first decision, with a bounded order |
| 6 | The rest velocity changes slowly compared with a brake-out. For a rotating frame, ω² × slot offset must be small against the planning acceleration | The guarantee erodes for that group's own members |

**Not claimed.**

- **Traffic, uncontrolled agents, and agents of a group with another rest velocity.** These are
  predicted over a finite horizon (40 s at most), not covered by the invariant. A mover that turns
  outside the `velocity_uncertainty` and `acceleration_bound` you declared can cause a conflict.
  It is reported.
- **A fresh `Memory`, a newly appeared agent, or a tracking error beyond the tolerance** can start
  an agent without a certified plan. Reported on the first decision.
- **Liveness.** Nothing guarantees that every agent arrives. Gridlock is detected and reported,
  not solved.

**The evidence** is the swept clearance of the realised 60 Hz trajectories, final hold included,
computed by a checker in the reference host that shares no code with the library's own sweep
([acceptance.md](acceptance.md)). In the A01 and A02 flights no decision was made in tier 3 or 4,
which is the design's own test that no assumption was broken.

## What it does not do

| Not included | What that means for you |
|---|---|
| Rendezvous, sockets, slot assignment (release B) | You assign slots. `OrderKind::Approach` is declared and never issued |
| Assembly adapter for installed engines (release C) | Not started |
| Attitude | The pilot's. `Guidance::has_orientation` is never set |
| A global route planner | It follows the waypoints and corridors you give and detours locally round one sphere at a time. Clustered obstacles make it report `needs_new_route` early |
| Orbits, gravity | Straight-line prediction in a non-rotating frame. Move the frame with the fleet |
| Reciprocity with traffic | A contact is never assumed to yield. Agents take all of the avoidance |
| Right-of-way rules among contacts | Every contact has absolute right of way |
| Per-entity quarantine | One bad number rejects the whole tick, for everyone |
| A spatial index | Every pair is looked at every tick. See [Cost](#cost) |
| Old saves | A `Memory` of another `memory_version` is rejected, not migrated |
| Anything but spheres | Collision proxies are a bounding sphere, optionally refined by a set of spheres |
| Moving anything | It recommends. Your pilots and your physics move the bodies |

## Unsupported or untested cases

Things the code accepts but no flight has shown:

- **`Style::precise()`.** Validated and unit-tested. Never flown in a whole scene.
- **`GroupMode::Formation` on a rotating frame.** A04 has moving frames, none of them rotating.
- **An agent, or a `Traffic` contact, as a group's leader.** In A04 the leader and the target are
  `Obstacle`-kind contacts.
- **Escorts without slots.** Two slotless escorts whose bearings are closer than the hard spacing
  cannot both settle, and the group never reports ready. Supply slots.
- **Compound proxies in a whole flight.** Unit-tested only. On a spinning body they fall back to
  the bounding sphere. Passing sides and detours always go by the bounding sphere, so an agent is
  steered round a compound body wider than its spheres require. A berth inside the detour
  radius of a compound obstacle (within 5.25 m of one of its spheres with the defaults) is
  not routed to: the agent flies straight at it and only the selection keeps it clear, as
  it did for every obstacle before berths beside a one-sphere obstacle were routed to
  ([design.md](design.md), section 4.3).
- **Waypoint routes and corridors in a whole flight.** Flown by tests only
  (`tests/test_route_flight.cpp`: one agent and small groups, turns of 30 to 150 degrees into
  corridors of 3 to 10 m, runs of 150 m); the acceptance scenes give destinations and no
  route. A corridor is a preference, not a constraint of the check: agents slow for a turn so
  as to stay inside the next run's corridor, but an agent that reaches a turn with less room
  than its slow-down needs, joins a run from outside it, or is pushed out by avoidance does
  leave it. So does an agent whose way round an obstacle lies outside: with an obstacle of
  radius 8 m on the axis of a corridor of 8 m it flew up to 16.1 m from the axis. While it is
  outside, its reason is `RouteBlocked` and the group reports `needs_new_route` (in that flight
  from several seconds before it left); its status stays `Valid` and it does not stop. A
  corridor does not keep agents out of anything: declare that as a contact. The slow-down looks one turn ahead only: an agent that comes out of one turn
  faster than a short run lets it slow for the next is not held back for the second in advance.
  A member starts to steer for the next waypoint up to a spacing before the one it is flying to
  (on the first run a trailing member turns with its group, its slot offset earlier still), and
  the corridor of the next run applies from there. `Waypoint::speed_cap` holds until the member
  has passed the waypoint (`tests/test_waypoint_cap.cpp`), with one case left: at a turn at the
  *first* waypoint a member on the inside of the turn loses the cap when it starts to steer on,
  because the first run has no start the library remembers and so no direction of its own.
- **A `Hold` on a moving or rotating frame through JetSelect.** A01 through JetSelect holds fixed
  berths only.
- **Per-axis `Ability` limits, command latency and response time in an acceptance flight.**
  Covered by unit tests and by a lagged test pilot, not by the acceptance cases.
- **More than 256 agents or 32 groups** needs a rebuild with other capacity macros. Not tried.
- **The weak member's own avoidance of the crossing vessel (A02).** The fixture's intruder never
  comes nearer than 4.709 m to agent 107's path whatever its schedule, so 107 did not have to
  give way to it. The track was not moved to make it.
- **Coincident centres** get `UnavoidableConflict`, `host_assist` and a zero-acceleration coast.
  Bounded and finite, but not a separating manoeuvre: no direction separates two bodies at one
  point. At any other distance inside a required gap (a drone released beside a hull, a
  clearance you have just tightened) the agent backs out, in `UnavoidableConflict` with
  `host_assist` until the gap is open ([design.md](design.md), section 4.7).

## Cost

One `step()`, one thread, GCC 13.3 `-O3`, on a shared Xeon at 2.30 GHz (a virtual machine, not a
desktop core). "Sparse" agents hardly interact; "crowded" ones cross and berth together.

| Agents | Sparse, median / p95 | Crowded, median / p95 |
|---|---|---|
| 30 | 0.43 / 0.54 ms | 0.55 / 2.71 ms |
| 84 | 3.16 / 4.01 ms | 5.08 / 15.08 ms |
| 256 | 30.1 / 38.3 ms | 47.2 / 82.3 ms |

The 30 and 84 rows are the smallest of three repeats per tick; the 256 row is a single run. All
were measured at the current head while other work ran on the same machine.
[benchmark.md](benchmark.md) has the full report, with Clang (10 % to 20 % faster), p99, work
counters and a profile, measured with care on a slightly earlier core.

- **The provisional target, 2 ms p95 at 84 agents, is missed** in both scenes, by a factor of 2
  and of 7.5. Nothing has been optimised yet.
- **Cost grows with the square of the agent count** even when nobody interacts, because every
  other body is swept for every agent every tick. There is no spatial index.
- **A large declared uncertainty costs clearance, not time.** `velocity_uncertainty` and
  `acceleration_bound` are accepted up to 1e12 and no longer change what a sweep costs (they once
  did: a tick with `velocity_uncertainty` 1e12 did not return). What they do is grow the contact's
  keep-out over the time it is predicted for: with `acceleration_bound` 20 its radius would be
  16 km after 40 s. Thirty agents flying 200 m from such a contact all report
  `UnavoidableConflict` on every tick, where with `acceleration_bound` 0 all are `Valid`. That is
  the answer to the number that was declared. Declare what the mover can do.
- **At 20 Hz one tick is 50 ms.** 256 agents take most of that in the sparse scene, and more than
  that on many ticks of the crowded one.
- **No heap allocation**, on the first tick or any later one, in every case measured.
- **Memory:** 257,072 bytes of `Memory` at the default capacity (you keep two), plus a workspace
  of 97 kB for the school and 856 kB for 256 agents, 32 groups, 64 contacts and 256 proxy spheres.
- The 30-drone school of A01 costs 0.55 ms median, 0.82 ms p95, 1.0 ms at most.

## Known weak points

**A late member can strand itself inside its own formation.** In the benchmark's crowded scene, a
school member that arrives after the ranks between it and its berth have filled flies into the
back of the parked block, stops, and stays `Blocked` with `host_assist` until the run ends.
Sidestep and flip do not get it out. Measured at the current head:

| Agents | Arrived | Smallest swept gap |
|---|---|---|
| 84 | 84 of 84 | 2.636 m |
| 86 | 84 of 86 | 2.894 m |
| 88 | 86 of 88 | 2.448 m |
| 90 | 90 of 90 | 2.325 m |
| 256 | 253 of 256 | 1.840 m |

Clearance is kept in every one; this is a liveness failure. What is missing is a route to a berth
round occupied berths. Until then the remedy is yours: the agents ask for it, and slots are yours
to reassign. That remedy has not been flown. **Not fixed.**

**Low ids do more.** Agents decide in order of priority, then id, and each sees the new plan of
those before it. Low ids win ties and do more of the dodging. In A03 the lower id moved sideways
first, at 1.25 s, and the other at 1.80 s; with the ids exchanged it was again the lower id. The
exact head-on pair is therefore not flown as a mirror image.

**Leaving a station that is in the way is local, and for one body at a time.** An agent
whose station lies on the track of a body that will not go round it (a vessel through a
berth, an obstacle on a formation's track, a member of a group on another frame) leaves
early for the nearest point clear of that track, reports `Waiting` with the reason for the
body, and returns when it has gone by ([design.md](design.md), section 4.12). That point
can be in the way of a second body, on a neighbour's berth or in an obstacle; the agent
then gets as far as its checks allow, and what remains is the old late reaction: a station
kept until about 4 s before contact and `UnavoidableConflict` from there. The same holds
for a body that turns onto a station at short notice, and for an agent that has no goal
at all (nothing to leave). Of two agents on station in groups on different frames, the one
of lower priority, then lower id, leaves. While an agent gives way its order's
`target_position` is the stand-off point, not its slot, and its group is not `ready`.
Flown in single encounters and by a random scene generator only, in no acceptance case.

**Giving way to a crossing vessel at the bare gap.** Where the conflict is real, a lone drone
gives way and waits as close as the required gap allows: 1.25 m, as the design record has it
from a flight with the A01 intruder re-timed. Nothing asks a stop for more room than that.

**Crossing ahead of a vessel without a clean stop.** For 1.5 s to 2.7 s an agent that crosses
ahead of a vessel flies with `Reason::NoCleanStop`: carrying on is predicted clear, an emergency
stop in that window would end on the vessel's track. It is chosen only when flying on keeps more
room than stopping would.

**A group's velocity step throws its members off station.** In A04 the target changed velocity by
3.3 m/s at once. The three agents on station were pushed up to 6.844 m off and took 11.383 s to
get back, with pilot saturation reported on 45 agent physics ticks. Clearance held. Give tracks
an acceleration (`Frame::acceleration`) instead of a step where you can.

**A follower closing on a slower leader chatters.** At the edge of the invariant the candidate
set has no gentle way to slow down along the heading, so the agent alternates between keeping its
plan, one tick of full acceleration and a coast. The design record counts two isolated one-tick
bursts in each A01 flight. The cause is not removed.

**The reason string overstates.** With `Style::loose()` an agent whose flock terms ask for less
room than the comfort distance reports "avoiding an agent" while nothing is in its way: 4,078 of
32,940 agent-ticks in the A01 baseline. The phase label can also alternate between `avoid` and
`approach` every few ticks while the orders stay smooth (agent 107 in A02).

**Whole-tick rejection.** One NaN in one track rejects the tick for everyone. Orders in force
carry the fleet for 0.1 s and then everyone brakes. Validate inputs you do not trust with
`validate()` and drop the bad entity yourself.

**A cruise speed is not a speed limit.** `Style::cruise_speed` and `Waypoint::speed_cap` cap the
speed an agent prefers. An agent that has to get out of the way may fly up to 95 % of
`Ability::max_speed`: a school held to 1.5 m/s reached 4.3 m/s clearing the track of a vessel
that overtook it (`tests/test_speed_cap.cpp`). `Guidance::speed_cap` is raised on those ticks to
what the order's own reference reaches, so the reference never exceeds the cap it is sent with.
A hard limit belongs in `Ability::max_speed`.

**An intent stops where its target is now going.** An agent whose target is about to be moved
announces a stop it will not make. Corrected at the next tick; the two hard checks do not depend
on it.

**Response time is modelled crudely**, as extra hold before the expiry brake. A pilot that also
lags inside the commit is left to the tracking tolerance.

### Wrong mass and weak thrusters

A01 was re-flown through JetSelect with the body deliberately different from what `Ability` and
jetselect were told (`flightweave_school_jetselect --crossing --shift auto` with
`--true-mass-factor` or `--thrust-factor`). These are diagnostic flights, not acceptance runs.
The nominal flight arrives at 54.883 s.

| Body | Result | What happened |
|---|---|---|
| Mass × 0.95, × 1.1, × 1.25 | Pass | Last arrival at 54.900 s, 54.883 s and 54.967 s |
| Mass × 1.6 | Pass | The body delivers 1/1.6 = 62.5 % of each ordered acceleration. The threshold for derating is 60 %, so it is **not flagged**. Last arrival at 55.267 s to 58.717 s, with 48 to 77 agent-seconds of `Waiting` |
| Mass × 0.85 | **Fail** | The lighter body over-delivers: 2.1176 m/s² against the scene's limit of 2. All 30 arrive at 54.950 s and the smallest gap is 3.120 m. The pilot and the host own that limit, not the library |
| Thrust × 0.2 | Pass | 102 to 108 saturated agent physics ticks, reported; 21 or 22 agent-ticks of `LimitedAuthority`; 109 to 114 agent-ticks of `UnavoidableConflict` with `host_assist` (see below); smallest gap 3.030 m; last arrival at 55.300 s |
| Thrust × 0.15 | Pass | 372 to 447 saturated ticks; 183 to 264 agent-ticks of `UnavoidableConflict`; last arrival at 59.100 s to 60.117 s; smallest gap 3.132 m |
| Thrust × 0.1 | **Fail** | 26 or 28 of 30 arrive; in two runs agents 124 and 130 are 6.3 m and 1.3 m from their finish and still moving at the deadline, in the third four agents are within 0.2 m. `Ability` is untruthful by construction. `UnavoidableConflict` is reported on 1629 to 1717 agent-ticks. The smallest gap was 2.244 m |

So an honest envelope matters more than a generous one, and under-delivery just above 60 % goes
unnoticed.

**A derating raises an alarm in a tight formation.** When an agent is derated (or its
`Ability::authority` is lowered), the brake-out of the plan it is flying is lengthened to match
on the same tick. In a school at cruise the agent ahead or behind is then no longer clear of it,
and both report `UnavoidableConflict` / `InvariantLost` with `host_assist` until the spacing has
opened, about a quarter of a second each time. In the weak-thruster flights above that is every
`UnavoidableConflict` of the × 0.2 and × 0.15 rows; no clearance was lost in them. Before this
was so, those flights reported none, and planned on a brake the body had just been found not to
have.

**After a loss of authority a stop that cannot be made is not made better.** A drone 34.7 m from
its berth at 6.9 m/s whose `Ability::authority` falls from 1.0 to 0.3 cannot stop short of an
obstacle 3 m behind the berth. That is reported on the tick that sees the drop
(`UnavoidableConflict`, `host_assist`, 7.3 s before the gap is lost). The order is then a `Stop`
at the planning brake, 85 % of what the body has left, flown straight: it comes to rest 8.67 m
inside the obstacle's surface. With the body's whole brake it would be about 1.7 m inside. Nothing
uses that margin in an emergency and nothing steers round. Reproduce with the test
`authority drop: a stop that can no longer be made is reported at the drop`.

## Platforms

- **Measured here:** GCC 13.3 and Clang 18.1 on Linux x86-64. Both give the same state hashes for
  every acceptance case.
- **CI:** the library, tests and examples build and pass with GCC, Clang, AppleClang and MSVC,
  and with Clang's address and undefined-behaviour sanitizers. No number on these pages comes
  from MSVC or AppleClang.
- **Unreal:** [unreal/](../unreal/README.md) is a thin example. Its unit, frame and order
  boundary is compiled and tested without the engine. Its subsystem, component, build rules and
  plugin descriptor have never been compiled against Unreal here, and nothing has run in the
  engine. An integrator reported that the core module builds and links under Unreal 5.9 with
  MSVC; that was not reproduced here.
- **Bit-identical replay is claimed for the same build only.**

## Left for releases B and C

Not implemented, and no function is declared for them.

| Release | What | Reserved in release A |
|---|---|---|
| B | Moving targets with sockets, staging and approach axes; one-to-one slot assignment with pinned and ineligible members; approach, alignment and a ready-to-latch recommendation; hold outside an occupied corridor; withdrawal | `OrderKind::Approach`; `Phase::Staging`, `Align`, `FinalApproach`, `ReadyToLatch`; `Guidance::has_orientation`, `orientation`, `target_offset`; `FlightState::Excluded` for locked drones; `GroupReport::unmatched`; `point_position` and `point_velocity` for a socket on a rotating body |
| C | An adapter that turns a payload with locked drones into one jetselect ship: combined mass and inertia, engine bindings, feasibility of a leg | A separate target that links jetselect. The core never does |

Also out of release A: a route to a berth round occupied berths, a cheaper far field or a spatial
index, per-entity quarantine, migration of old `Memory`, and a finished Unreal plugin.
