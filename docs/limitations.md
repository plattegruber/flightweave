# Known limitations

Read this before you build on flightweave. It lists what each safety claim rests on, what the
library does not do, what it costs, and where it is known to be weak. Measured numbers come from
a simulator, not from a game. When something here is fixed or a new limit turns up, change this
page in the same commit. The full list of risks, with the flights behind each, is section 12 of
[design.md](design.md#12-known-risks).

## The short version

1. **It has flown one scene per case, with one seed, in one simulator.** Every acceptance case
   passes. None has been flown in a game, and release A has no second scene to compare with.
2. **A crowded school can still shut a member in.** The stranding found by the benchmark (2 of
   86, 11 of 256) is mostly answered: over eight small shifts of the scene at nine agent counts,
   65 of 72 flights arrive in full. In the other seven one to four agents end between berths that
   are held; they keep their clearance, stop, report `Blocked` and ask for help, and the host
   remedy for it (handing berths on) is flown and brings everyone home.
3. **It is too slow for 84 agents that cross through one another.** The provisional target is 2 ms
   p95. It is met when the agents hardly interact (0.7 ms) and missed when they cross (4.6 ms).
4. **The safety claim holds among your own drones, not against traffic.** Against anything that
   does not cooperate there is prediction, and a report when prediction fails.
5. **The library believes what you tell it.** An `Ability` that promises more than the body has,
   or a pilot that does not follow the reference, breaks the claim. Both are reported when they
   show, and not prevented.
6. **A pilot must brake when its order runs out.** That branch is the safety net for a late or
   rejected tick.
7. **Low ids do more of the dodging.** Deterministic, stable, and visibly asymmetric.
8. **The Unreal example's engine-facing half has never been compiled here.**
9. **Docking is not safe to rely on yet.** B01 and B02 pass, but a review found four serious faults.
   A second review found more. All of them are repaired as far as is known, and the last repairs have not
   been reviewed yet: see [Docking](#docking). Release C, the assembly adapter, does not exist.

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
| Assembly adapter for installed engines (release C) | Not started. You latch, and say so |
| Attitude | The pilot's, except for a drone with a docking: from its staging point on its orders carry one |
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
  comes nearer than 19.031 m to agent 107's path whatever its schedule, so 107 did not have to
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
| 30 | 0.13 / 0.15 ms | 0.17 / 1.14 ms |
| 84 | 0.64 / 0.70 ms | 0.84 / 4.62 ms |
| 256 | 4.2 / 4.5 ms | 6.9 / 21.7 ms |

Every row is the smallest of three repeats per tick, measured on the present code with nothing
else running on the machine. [benchmark.md](benchmark.md) has the full report, with Clang (up to
9 % faster on the crowded p95, no faster on the medians), p99, work counters, a profile, and the
figures from before the speed-up.

- **The provisional target, 2 ms p95 at 84 agents, is met in the sparse scene and missed in the
  crowded one**, there by a factor of 2.3. About one tick in six of that flight is above 2 ms, all of
  them while the two teams cross.
- **More speed there would change results.** Everything found that leaves every decision as it is
  has been done or is worth less than 5 %. What remains is to decide less often, to look at fewer
  candidates or to look less far ahead; each would need the acceptance cases and the crowded schools
  judged again. The list, with what is known of each, is in
  [benchmark.md](benchmark.md#what-is-left).
- **Cost grows with the square of the agent count** even when nobody interacts: every agent looks at
  every other body every tick, 64 ns a pair at 256 agents. There is no spatial index.
- **A large declared uncertainty costs clearance, not time.** `velocity_uncertainty` and
  `acceleration_bound` are accepted up to 1e12 and no longer change what a sweep costs (they once
  did: a tick with `velocity_uncertainty` 1e12 did not return). What they do is grow the contact's
  keep-out over the time it is predicted for: with `acceleration_bound` 20 its radius would be
  16 km after 40 s. Thirty agents flying 200 m from such a contact all report
  `UnavoidableConflict` on every tick, where with `acceleration_bound` 0 all are `Valid`. That is
  the answer to the number that was declared. Declare what the mover can do.
- **At 20 Hz one tick is 50 ms.** Taking the smallest of three or five repeats, every tick fits it: at
  most 27 ms, at 256 crowded agents. Single samples there do not always: the largest was 25 ms to
  49 ms in eight of nine runs and **70 ms in the ninth**, on ticks that take 24 ms or less in other
  runs. The machine is shared and slows fixed arithmetic too, but by less than that, so the cause of
  the 70 ms is not shown ([benchmark.md](benchmark.md#results)). At 2 ms a tick 256 agents do not fit
  in any scene.
- **No heap allocation**, on the first tick or any later one, in every case measured.
- **Memory:** 384,056 bytes of `Memory` at the default capacity (you keep two; 122,880 of them are
  for docking and unused without it), plus a workspace
  of 97 kB for the school and 856 kB for 256 agents, 32 groups, 64 contacts and 256 proxy spheres.
- The 30-drone school of A01 costs 0.17 ms median, 0.26 ms p95 and at most 0.6 ms (GCC; the baseline
  flight, three runs).

## Known weak points

**A late member of a crowded school can still be shut in.** In the benchmark's crowded scene a
school member that arrived after the ranks between it and its berth had filled used to fly into
the back of the parked block, stop, and stay `Blocked` with `host_assist` until the run ended.
Now an agent whose line to its berth is closed by taken berths is led round them, and of two
stalled agents that shut each other in one backs out ([design.md](design.md), 4.3 and 4.9).

Which agents strand is chaotic: a millimetre changes it. One flight per count is a draw, so the
scene was flown at eight shifts of the start, from 1 mm to 50 cm:

| Agents | Flights with every agent on its berth, before | Now | Smallest swept gap now |
|---|---|---|---|
| 86 | 2 of 8 | 6 of 8 | 1.540 m |
| 88 | 0 of 8 | 8 of 8 | 2.729 m |
| 120 | 1 of 8 | 8 of 8 | 2.090 m |
| 200 | 1 of 8 | 8 of 8 | 1.943 m |
| 256 | 0 of 8 | 8 of 8 | 1.510 m |

At 96, 140, 160 and 240 agents it is 27 of 32. Eight of eight is what was flown and not a promise
for that count: **plan for a stranded agent.** What still strands is an agent, or a few, shut in
between berths that are held. Nothing fits between two held berths at this pitch and a holder
does not move for it. All 13 such agents had stopped with their clearance kept and reported
`Blocked` with `host_assist` and the agent in their way. Coming to rest takes a while: for up to
30 s without progress (`blocked_after` + 3 `flip_cooldown`) an agent goes on trying, and may move
beside its berth while it is already `Blocked` (18.8 s at most for one agent in these 72 flights,
27 s in a tighter school at 10 m pitch). A berth that is enclosed on every side by
held berths cannot be reached at all, and is reported the same way.

The remedy for both is yours, and it has been flown: `fwhost::BerthExchange` in the reference
host (`host/include/flightweave_host/reassign.h`) gives the blocked agent the berth of the
holder in its way and sends that holder on toward the berth that could not be reached. With it
every agent of the seven flights that strand arrives (smallest gap 1.511 m; the slowest needed
127.3 s of the 180 s the scene allows), and so does an agent whose berth is the middle of a held
block of 27 (`tests/test_berth_route.cpp`). One scene at 12 m pitch: other schools were not
flown. `ctest -L crowded` flies fifteen of these flights; the whole table is in
[benchmark.md](benchmark.md#failure-found-agents-stranded-inside-their-own-formation).

The same route changes one acceptance flight: A02's weak member, whose berth lies behind a
lane-mate's, now passes under the school and comes up into its berth, and arrives at 101.1 s
where it took 97.9 s (150 s allowed).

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
Flown in single encounters (`ctest -R "give way"`) and by a random scene generator only, in no
acceptance case. In 50 generated scenes of a group on station driving through a parked school,
32 agent-ticks of `UnavoidableConflict` were left (599 before giving way existed) and no loss
of clearance went unreported (34 before). **The 32 are not explained.** The generator was a
scratch program and is not in the repository, so that count cannot be reproduced from it.

**A berth close beside an obstacle is reached late, or not at all.** A berth nearer to an
obstacle's surface than an agent can hold (2 m with the defaults: `min_surface_gap` + margin +
`tracking_tolerance` + the hold allowance) is never reached; the agent reports
`GoalInsideKeepOut` and its group `needs_new_route` from the first tick. That is intended. Just
outside that limit the berth is reached with a wait: flown head-on at an obstacle of radius
10 m, a berth 2.0 m or 2.1 m clear leaves the agent stalled about 1.5 m short, reporting from
then on, and berths up to 2.4 m clear cost up to 17 ticks of `Waiting`; flown from behind the
obstacle, berths 2.3 m to 2.7 m clear cost up to 31 ticks close to the berth, with
`GoalInsideKeepOut` and `needs_new_route` reported for as long. Give a berth beside a hull
3 m of surface gap or more. Reproduce with `ctest -R "berths behind an obstacle"` and
`ctest -R "ready and needs_new_route"` (`tests/test_keepout_report.cpp`); the figures are in
[design.md](design.md), section 4.3.

**A target that is moved a little is not seen as moved.** A destination, slot or frame that is
given a new value without a new `Group::revision` starts a new progress record, and ends a
stand-off with another agent, only when it lands more than `progress.progress_epsilon` (0.5 m)
from where the old one would be. A smaller jump keeps both: an agent that is backing out for
another one then goes on doing so for up to 10 s. The design record reasons that such a jump is
flown off before the stall ladder takes its first step; no test shows it. Bump the revision
when you move a target. The large jumps are flown in `ctest -R "retarget"`.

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
`validate()` and drop the bad entity yourself. `validate()` compares every pair of ids and so
costs the square of the entity count; `step()` on a snapshot too large for its workspace does
not, and for more than 1024 unsorted entities of a kind it sees duplicate ids only between
neighbours in the array. Its `Result::problem` and status are still right; its
`Result::problem_count` can then be lower than `validate()`'s
(`ctest -R "oversized snapshot"`).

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
The nominal flight arrives at 54.883 s. All eight were flown on the code before the route round
taken berths with GCC; each command flies two or three runs and the ranges are over them. Only
the last row, thrust × 0.1, was flown again with that route.

| Body | Result | What happened |
|---|---|---|
| Mass × 0.95, × 1.1, × 1.25 | Pass | Last arrival at 54.900 s, 54.883 s and 54.967 s |
| Mass × 1.6 | Pass | The body delivers 1/1.6 = 62.5 % of each ordered acceleration. The threshold for derating is 60 %, so it is **not flagged**. Last arrival at 55.267 s to 58.717 s, with 48 to 77 agent-seconds of `Waiting` |
| Mass × 0.85 | **Fail** | The lighter body over-delivers: 2.1176 m/s² against the scene's limit of 2. All 30 arrive at 54.950 s and the smallest gap is 3.120 m. The pilot and the host own that limit, not the library |
| Thrust × 0.2 | Pass | 102 to 108 saturated agent physics ticks, reported; 21 or 22 agent-ticks of `LimitedAuthority`; 109 to 114 agent-ticks of `UnavoidableConflict` with `host_assist` (see below); smallest gap 3.030 m; last arrival at 55.300 s |
| Thrust × 0.15 | Pass | 375 to 399 saturated ticks; 155 to 174 agent-ticks of `UnavoidableConflict`; last arrival at 58.467 s to 59.467 s; smallest gap 2.969 m |
| Thrust × 0.1 | **Fail** | In all three runs 28 of 30 have completed their hold when the run ends at 90 s: agents 123 and 124, the rearmost pair, are then 0.12 m to 0.31 m from their finish and still settling at 0.05 m/s to 0.19 m/s. Nobody is left far out (before the route round taken berths agent 104 ended at rest 19.3 m short in two of the three runs). `Ability` is untruthful by construction. `UnavoidableConflict` is reported on 1632 to 1701 agent-ticks. The smallest gap was 3.055 m |

So an honest envelope matters more than a generous one, and under-delivery just above 60 % goes
unnoticed.

**A derating raises an alarm in a tight formation.** When an agent is derated (or its
`Ability::authority` is lowered), the brake-out of the plan it is flying is lengthened to match
on the same tick. In a school at cruise the agent ahead or behind is then no longer clear of it,
and both report `UnavoidableConflict` / `InvariantLost` with `host_assist` until the spacing has
opened, about a quarter of a second each time. In the weak-thruster flights above that is what
the `UnavoidableConflict` of the × 0.2 and × 0.15 rows was traced to when the behaviour was
introduced (the × 0.15 row has moved since and was not traced again); no clearance was lost in
them. Before this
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
- **Also run here:** the whole suite of the default options with GCC 13.3 in a Release build under
  the address and undefined-behaviour sanitizers, 449 of 449, nothing reported.
- **CI** is set up to build and test with GCC, Clang, AppleClang and MSVC, and with Clang's
  address and undefined-behaviour sanitizers, and passed on all of them at `c88806e`
  (31 December 2026). No number on these pages comes from MSVC or AppleClang, and none of the
  Windows commands in the README was run here.
- **CMake 3.21,** the declared minimum, was tried by hand: versions 3.21.4, 3.24.3 and 3.28.3
  configure, and 3.21.4 builds and passes the tests it was run on. The CI job for 3.21.4
  passes too.
- **Unreal:** [unreal/](../unreal/README.md) is a thin example. Its unit, frame and order
  boundary is compiled and tested without the engine. Its subsystem, component, build rules and
  plugin descriptor have never been compiled against Unreal here, and nothing has run in the
  engine. An integrator reported that the core module builds and links under Unreal 5.9 with
  MSVC; that was not reproduced here.
- **Bit-identical replay is claimed for the same build only.**

## Docking

Release B, flown on the reference host and, for B01 and one seat of the cassette, through JetSelect.
Never on another host and never on hardware. The full list is in
[design-b.md](design-b.md#15-known-risks).

**A second review, on 31 December 2026, found more serious faults.** Each was reproduced with the
reference host and its checker. They were repaired the same day. A third review was stopped early, on
purpose; what it had found by then is the first entry:

- **Open: a formation member whose slot is right in front of a socket can keep a drone out for ever,
  if the vessel has a second socket.** The member makes room, returns to its slot, the drone backs
  out, and so on: 22 entries in 30 minutes, no conflict and no rule broken. In a search aimed at such
  slots (within 5 degrees of the axis) 43 of 551 drones never docked with two sockets, and none of 551
  with one; with random slots 3 of 933 and none of 943. Not repaired, and the cause is not known.
  **Keep formation slots away from the front of sockets in use,** or take the member out of its group
  while somebody docks.

What the second review found:

- **A drone in its corridor or at its seat could be hit by a body that crosses,** on a constant
  course that the snapshot gives truthfully, with an exact pilot and no order lost, whether it was
  called back or not. It began to leave, turned back because the way out was not clear to its end,
  and stayed in the body's path. Now it counts on getting out of the way once it is outside, leaves
  while it can, and waits if it can leave later. Flights made for this, with bodies aimed at the
  corridor and nobody latching, on seeds never flown before:

  | 33,244 flights | Before | Now |
  |---|---|---|
  | Nearer than 1 m to the body | 128 | 6 |
  | Hulls in contact | 18 | 1 |
  | The spheres overlap by up to | 4.67 m | 0.78 m |
  | Another rule broken | 38 | 16 |
  | `UnavoidableConflict` in | 1,711 flights | 1,282 flights |
  | Got ready | 24,888 | 24,821 |

  **It is much rarer, not impossible, and it can meet other flights than before:** 155 of the 166
  are gone, but the six and five others were clean with the old code. The drone sets out because it
  could not leave later, and half way out no way is clear. In two sets of the same size that were
  looked at during the repair 8 flights still come too near, the worst with an overlap of 1.28 m. Of
  the 16 others, seven are of a drone that is called back while a body comes, and **goes on into its
  corridor and waits there** until the body has passed. That is allowed since (`docking.h`,
  `approach_speed`), and the checker as it is now counts 9. Two of these come 0.5 mm too near to
  their owner, four are up to 0.02 m/s over the top speed, and three are out of the funnel in the
  first half second, where the flight begins. A certified way out says that the drone can always
  leave, not that the space outside is free. **Keep traffic away from corridors and seats in use,
  and latch or clear them early:** a drone that is latched at once stands in there for seconds, not
  for a minute.
- **The warning of it is short, and mostly a false alarm.** All flights that ended too near reported
  `UnavoidableConflict` before. But about 4 of 100 flights with a body aimed at the corridor report
  it, and only 1 in 200 of those come too near. `time_to_violation` does not tell them apart: it ran
  down to 1.1 s or less in all that ended too near, and to less than 1 s in 37 of 100 that did not.
  Take it as a reason to look, not to brake. (Counted in 3,453 flights chosen because many of them
  had a conflict before.)
- **One formation member could still block a docking, or a release, for ever.** Of the 3,549 slots
  tried on the trailing side of a turning owner none blocks the way in now (before: 79), and none of
  1,567 random members near the axis a release (before: 6 of 1,737), nor of 7,771 others.
- **`assign()`, asked every few seconds, could send a drone to and fro between two free sockets for
  ever.** In none of 528 pairs of sockets it does now (before: 36), with the default `keep_price`.
- **A drone without a group that is undocked or called back drifted away** at about 1 m/s. It stops
  beside its owner now, some 30 m from the centre of one with a radius of 10 m. There it can be in
  the way of others: 18 of 3,000 plain crowds have a tick of `UnavoidableConflict` instead of 11,
  all with noise, pushes or lag, and no rule is broken. Give it a destination or a group soon.
- **Open: `assign()` does not know of `NoWayOut`.** It can keep a drone at a socket that `step()`
  refuses for good while another one would take it. It remembers one socket for each drone, and with
  two of that kind it would send it to and fro, so it does not leave the pair out by itself. Exclude
  the pair with a `PairCost` of infinity.
- **Open: to unlock without the grant can endanger others.** Nobody has made room then: a drone let
  go in front of one that passes, or into a neighbour's corridor, is in conflict from the first
  tick. Set the command to `Withdraw` and unlock at `ReadyToRelease`.
- **Open: with orders lost on top of latency, at a turning owner, a docking may take minutes or
  never end.** B01, 12 flights each, 600 s; how many got ready, and after how long on average:

  | Spin | Orders lost | Latency 0 | 1 period | 2 periods |
  |---|---|---|---|---|
  | 0.05 rad/s | 5 % | 12, 50 s | 12, 103 s | 11, 217 s |
  | 0.05 rad/s | 10 % | 12, 105 s | 5, 157 s | 1, 89 s |
  | 0.10 rad/s | 5 % | 12, 53 s | 9, 235 s | 9, 205 s |
  | 0.10 rad/s | 10 % | 11, 343 s | 2, 441 s | 2, 486 s |

  With 2 % lost all 12 are ready in 33 to 52 s. A lost order looks like missing thrust, and the
  drone goes by what it seems to have (see below). **If orders get lost, do not report the achieved
  acceleration** (`Feedback::has_achieved_acceleration = false`): then all 12 are ready after 32 to
  33 s in every row. The price: a thruster that has really failed is not noticed.

**Four serious faults, found by a review on 30 December 2026.** Two went at once, two with the repairs above:

- **Repaired: a drone that brakes harder than it accelerates left its corridor when orders stopped.**
  The way out counts only on what the drone can accelerate with in every direction, axis limits and
  authority included. Of 262,436 cut-offs in 600 random flights with ratios from 1 to 6, lag, latency
  and axis limits none left the funnel (before: 14,558 of 68,444). The price: a weak drone is refused
  (`NoWayOut`) at a socket that turns fast, where it was let in without a way out before.
- **Repaired: two flying drones came nearer than the required gap.** Where one of two has a docking,
  new plans leave room for the declared thrust lag of both. In 13,000 random flights the nearest was
  1.46 m where 1 m is required (before: 0.39 m). **Declare `response_time`**: a lag that is not
  declared is not allowed for. One case is left, and it is not of the docking (below).
- **Repaired in the second round: a drone called back while a body crosses its corridor backed out into it.** It stays, or
  goes on in, until the way out is clear to its end. None of 2,000 flights made for this came nearer
  than 1 m (before: 62), but in others staying is what got it hit: see above. The figures that follow are from before the second round. With bodies on random courses at 1 to 8 m/s 1 of 12,000
  flights came nearer than 1 m, 0.988 m, and reported the conflict (before: 7 of the same). Pilots with a
  lag are worse: in 4,129 flights with random lag and latency 7, the nearest 0.55 m, before the last
  of the repairs. If the orders stop as well while a body crosses the way out, nobody is there to
  avoid it: that is not covered, and about 1 cut-off in 15 then ends too near (before: 1 in 20).
- **Repaired in the second round: a member that holds a slot near the owner could block a docking for ever,** in 32 of 84
  cases tried. It is led out of the way now and all 84 get ready, but other slots still blocked it: see above.

**What the wide random crowd shows now.** One or two vessels, escorts, bystanders, passers-by, bodies
that cross, noise, pushes, lag, up to 20 % of the orders lost. The seeds 600000 to 604999 were flown
once, after the last repair, and nothing was changed for them:

| 5,000 flights each, before the repairs and now | Wide crowd, before | Wide, now | Plain crowd, before | Plain, now |
|---|---|---|---|---|
| A rule was broken in | 17 flights | 3 | 7 flights | 0 |
| `UnavoidableConflict` in | 466 flights, 22,818 ticks | 220, 5,022 | 47, 3,086 | 26, 928 |
| Nearest: two drones | overlapping by 1.59 m | 1.24 m | overlapping by 0.20 m | 1.50 m |
| Nearest: a vessel or a body that crosses | overlapping by 2.48 m | 1.00 m | 1.00 m | 1.00 m |
| Docked | 11,800 | 13,112 | 12,032 | 12,032 |
| Neither in nor refused at the end | 1,176 drones | 283 | 9 | 9 |

The three are small: a hold called ready after 0.483 s instead of 0.5 (600888, noise), a dip 3 mm
deeper than allowed with 16 % of the orders lost (601957), 2.4 mm/s over the top speed (602612). The
first and the last were there before. 15,000 more wide flights (300000, 400000 and 500000 on), in
which faults had been found and repaired, have 1 broken flight now and had 37.

After the second round the same 5,000 wide flights have 1 that breaks a rule, 212 with a conflict
(4,594 ticks) and 13,123 dockings; the nearest two drones came is 1.16 m. After the last change
3,000 flights each on new seeds, wide from 710000 and plain from 720000, break none: 141 and 18 with a
conflict, nearest two drones 1.44 and 1.50 m, and as many dock as before.

To fly one of them: `flightweave_school --crowd-docking 403715 1`.

**Open, and a rule is broken in each:**

- **Two agents with goals of their own meet beside a vessel, and none of them docks.** One holds a slot
  that moves with the vessel, the other flies past. Neither finds a plan with a clean stop, both go
  on, and the one that passes notices too late: 0.15 m between them in seeds 200765 and 403715. It
  reports `UnavoidableConflict`; the one on the slot reports nothing worse than `NoCleanStop`. This is
  the part of the library that also works without sockets: with every socket taken away while
  the two are still 12 m apart they come as near. (Taken away from the start, they do not meet.) A
  repair would change what flights without sockets do, and the spheres did not touch, so it stays as it is for now.
- **A body that crosses still finds somebody now and then.** In 3,000 flights made to be hard, by a
  program that is not in this repository (everything at once, turning vessels, 50 to 100 ms
  between two snapshots), one drone came to 0.93 m of such a body. It reports the conflict. After
  the first repairs there were three such flights, the nearest 0.55 m. Over the same flights,
  before any repair, after the first and now: 847, 152 and 75 steps with somebody too near, 115, 1
  and 1 with `ReadyToLatch` that was not true (56 mm/s where 50 are allowed), 133,142, 13,604 and
  13,415 ticks of conflict, 579, 352 and 350 of 6,994 drones not docked.
- **A drone that can hardly push away from its vessel** (0.96 m/s² in that one direction, 4.8 in the
  others) and is called back just outside the clearance dips to 0.729 m, 2 cm deeper than the checker
  allows (seed 100566). `docking.h` says at `approach_speed` how such a side counts.

**Lost orders look like missing thrust.** `Memory::authority_scale` falls to a quarter after seven
ticks that look like it, and is back four to five seconds after the last of them. An agent then
flies gently, which is right, and used to brake gently in front of somebody too, which is not: in
seeds 200045, 321441, 402551 and 502261 two escorts touched, an escort met a crossing body, and a
drone went 15 m past its corridor. With
sockets in the snapshot it brakes with all its `Ability` declares before it accepts a conflict. It is
better also if the thrust is really missing and the host does not know: with half of it 12 of 600
flights broke a rule, 47 before. Without sockets nothing was changed, so a formation alone still
has this.

What else a host will notice:

- **A body that stops across the way out turns a drone back** when it can still leave safely, also
  one that is half way in, and in the scenes flown it did not get in again while the body was there. That is
  wanted: leaving is the safe choice.
- **A socket that turns fast may be refused although there is a way in.** The search for a way out
  tries few directions. 13 of 2,291 drones in one set of random flights were never let in for that,
  up to 0.14 rad/s for the cassette of B01 is served. It is safe, and `NoWayOut` says so.
- **`UnavoidableConflict` appears now and then in dense traffic with noise, a push or thrust lag:** in
  about 1 of 25 flights of the wide crowd, 1 of 200 of the plain one.
- **A drone called back just outside the clearance of its vessel may dip into it** before it has
  turned. That is allowed: it keeps the right to its corridor until it is out. The dip grows with
  `Socket::approach_speed`: 0.88 m of the required 1 m at 0.5 m/s, 0.72 m at 0.8 and 0.46 m at 1.2, with 3 ticks of latency. It brakes as hard as it may from the first order on, also when it
  has to stay because somebody comes through the way out. How far it can dip is stated at
  `approach_speed` in `docking.h`. It is in its funnel and on its way out.
- **`ReadyToLatch` is judged on the snapshots**, at 95 % of the tolerance for the position and 80 % of the
  others, so that the motion between two of them and rounding do not break the hold. With sensor noise
  larger than what is left the true motion can still leave a tolerance during `hold_time`.
- **In the wide crowd some never get in.** Of the 10,437 drones sent to dock in those 5,000 flights
  786 were refused for good (`NoWayOut`, `SpinTooFast`: weak ones at sockets that turn fast). Part of it is the price of the room for a late thrust:
  beside an idle drone 3 to 5 m from the corridor a new plan needs up to 2 m more than the kept one, so
  a drone may back out and come in again. A shorter thrust lag, or no idle drones there, helps. Seed
  139: four of five wait for each other and for a weak one to the end.
- **It may take long, or never end.** From 15 m beside the owner a docking took 140 s instead of 58.
  With two or three orders in a row lost again and again nobody arrives. There is no time limit:
  that is the host's. Of 2,816 drones in the random flights 10 were not latched at the end.
- **The hull is yours.** The library keeps the shoe in the funnel and the tilt within the tolerance.
  That nothing touches inside them is a promise the host makes with the numbers of the socket.
- **The checker of the reference host can be too strict at a start from an exact stop.** With `max_braking`
  below `max_acceleration` it takes the start for braking and reports an acceleration above the
  limit (seeds 15, 1258, 1355 and 1425 of a program that is not in this repository). The orders keep to `Ability`.
  It is left as it is, because a checker is not loosened here.
- **An owner that manoeuvres harder than it declares** sends its drones out, on the certificate they had.
- **Members that hold a slot near an owner in use** are led out of the way and stay off their slot
  until the room is not needed any more: `Waiting`, `MakingRoom`, and for whom. They are not stalled.
  An agent with a destination of its own is not led away. If it holds a place in front of a corridor, the drone
  waits: `OwnerCrowded`, and who it is.
- **Somebody without a goal is not moved.** Nor is a body that is not guided or has no authority. If
  it stands where a docking needs room, the drone waits, `OwnerCrowded`, and names it, and another
  one gets the turn. Give it a goal elsewhere. In 2,000 random flights with bystanders 9 of 4,670
  drones waited like that at the end. One more went in and out again without end, because an agent
  without a goal stood where its way out ends, and did not name it.
- **`NoWayOut` can be for good.** 18 of the same 4,670 drones were never let in, and the same number
  without any bystander.

## Left for release C

Nothing is declared for it.

| Release | What | Reserved in release A |
|---|---|---|
| C | An adapter that turns a payload with locked drones into one jetselect ship: combined mass and inertia, engine bindings, feasibility of a leg | A separate target that links jetselect. The core never does |

Also out of release A: scheduling who enters a filling school first, a cheaper far field or a spatial
index, per-entity quarantine, migration of old `Memory`, and a finished Unreal plugin.
