# flightweave design record

Release A: free flight and formation (A1 to A6, acceptance A01 to A05). Release B has a record of its
own, [design-b.md](design-b.md).

**This is the internal design record.** For using the library start with
[api.md](api.md), [tuning.md](tuning.md), [limitations.md](limitations.md) and
[acceptance.md](acceptance.md).

**Status of this document.** It describes what the code does. Every module is implemented
and `step()` runs the whole pipeline; where the implementation departed from the first
design the text below was changed, and section 15 lists those changes in one place together
with the flights of `fixtures/school.json` (acceptance A01, which passes) and what each
showed. Section 9 sets the measured values of those flights against its arithmetic. The
figures in section 10 are still arithmetic from the brief and the fixture (a kinematic
model of the paths, not the solver): predictions, not yet compared with realised
trajectories. A01 has also been flown with every drone a rigid body driven by jetselect
(`examples/jetselect/`, built with `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE`); it passes, and
section 15 records it. The jetselect figures in section 8 were measured with that example
at revision `545b50dc`, except where a figure is marked as quoted from the preparation of
this design.

Contents: [decisions](#1-decisions) · [contract](#2-the-contract-in-one-page) ·
[one tick](#3-one-tick) · [algorithm](#4-algorithm) · [safety](#5-safety-what-is-claimed-and-on-what-assumptions) ·
[determinism](#6-determinism-memory-and-capacity) · [defaults](#7-default-parameters) ·
[jetselect mapping](#8-order-kinds-and-jetselect) · [school.json](#9-numeric-analysis-of-schooljson) ·
[other acceptance cases](#10-the-other-acceptance-cases) · [review concerns](#11-how-the-review-concerns-were-resolved) ·
[risks](#12-known-risks) · [B and C](#13-left-for-releases-b-and-c) · [modules](#14-module-split) ·
[integration record](#15-integration-record)

---

## 1. Decisions

Three designs were proposed and judged. Two of them shared one idea and it won on every
panel: **every agent always holds a contingency it has already checked, and each tick it
commits to one more coordination period at most.** The third (reciprocal half-spaces solved
by a linear program) was the smoothest and cheapest, but its safety rested on a heuristic
cone plus a second, sampled re-check, and its fallback when the program was infeasible was
"minimise the violation". The brief asks for safety claims that survive realised
trajectories, so simple and checkable won over elegant.

| Topic | Decision | Why |
|---|---|---|
| Safety mechanism | Sequential candidate selection with a brake-out invariant (section 5) | The thing checked is the thing ordered. "Keep the last plan" is always a legal choice, so safety between cooperating agents is inductive and never depends on anyone yielding. |
| What is chosen | One of at most 30 attainable accelerations for one coordination period | No solver, no degenerate geometry. Each candidate is clamped to what the agent can do *before* it is checked; nothing is smoothed or clamped afterwards (brief A5). |
| Ranking | Lexicographic tiers (safety), then passing side, then a cost (style), then candidate index | Route, clearance and manoeuvre limits outrank flock style by construction, not by weights. |
| Reciprocity | None is assumed. Agents decide in (priority descending, id ascending); each sees the new plan of those before it and the old plan of those after | Removes the hole where both parties count on the other. Cost: lower ids do more of the dodging. Accepted and documented for release A. |
| Routing round obstacles | Tangent-cone turn of the *preferred* velocity, applied last, with a latched side | A 47 m sideways dodge takes about 7 s at 2 m/s²; left to avoidance alone the school would brake at the obstacle instead of flowing round it. Deflection has to start early, so it belongs in the preference. |
| Order kinds | `None`, `Coast`, `Velocity`, `Hold`, `Stop` (`Approach` reserved for B) | jetselect's `go_to` has no acceleration limit (it brakes this drone at about 7.4 m/s²; section 8). A far go-to cannot be validated against a 2 m/s² cap, so release A never issues one. |
| Order expiry | Every order carries `rest_velocity`, `fallback_brake` and `valid_until_tick`; an expired order *is* its certified contingency | A late or rejected coordination tick is safe by construction. |
| Order validity | One coordination period plus `order_grace_ticks` (default 1) | With no grace a single late `step()` makes the whole school brake. Each grace tick is paid for by certifying every contingency with that much extra hold. |
| Memory | Plain trivially copyable value, compile-time capacity (`FLIGHTWEAVE_MAX_AGENTS`, `FLIGHTWEAVE_MAX_GROUPS`) | Fixed decision; mirrors jetselect. Save, restore and rollback are copies. About 1 kB per agent. |
| Workspace | Caller storage bound once; size is a published linear function of host-controlled counts | No neighbour pool and no pair list exist, so a crowded scene can never cause a rejected tick. |
| `previous` / `next` | Must be different objects | Lets the step write carried memory straight into `next` with no staging copy; aliasing is rejected. |
| Ids | 64-bit, separate spaces for agents, groups, contacts; `no_id` is the maximum value | A third-party host should not have to renumber. Cross-kind references carry an `Entity` tag. |
| Output order | Ascending agent id, one entry per snapshot agent | Canonical without a separate sort; hashes compare directly under shuffled input. |
| Rebasing | Explicit `rebase(Memory&, FrameShift)`; a `frame_revision` mismatch rejects the tick | A forgotten rebase cannot silently mix frames. |
| Config changes | Allowed on any tick boundary; no fingerprint, no reset | Live tuning must not need a Memory reset. |
| Debug | Caller-provided sink; too small truncates and counts | Debug can never reject a tick or change an outcome. |
| Spatial index | None. Brute-force pair loop with result-neutral culls | The brief says profile first. 256 agents is 32,640 pairs. |
| Arithmetic | `+ - * /` and `sqrt` only in the decision path, `-ffp-contract=off` | Exactly rounded operations; no libm dependence. Bit-identical replay is still only claimed for the same build. |

Grafted from the non-winning designs: authority-proportional sharing and the closing-speed
look-ahead (from the half-space design, used for *comfort and anticipation only*); the
explicit `Stop` order, the `Excluded` flight state, membership events, `Group::revision`,
frame-mismatch rejection and the richer debug record (from the certified-contingency
design).

Not taken: Contact `yield_share` (a contact is never assumed to yield), a constraint cap per
agent (nothing is ever truncated), a config fingerprint, a pair pool, a hash grid.

---

## 2. The contract in one page

```cpp
Result step(const Snapshot& world, const Config& config,
            const Memory& previous, Memory& next,
            Workspace& scratch, std::span<Guidance> output);
```

Units are SI, doubles, radians. One non-rotating reference frame, which may translate.
Quaternions are w, x, y, z, Hamilton, active, right-handed, body axes to reference axes
(the fixtures' and jetselect's convention). Angular velocities are in reference axes.
Positions and velocities are of the body origin; `Agent::control_point` (body axes) is the
point that is guided to a slot.

**Inputs** (`snapshot.h`): `Clock` (tick, dt, seed, frame revision, snapshot age), `Agent`
(id, group, flight state, pose, proxy, control point, `Ability`, spacing, priority, slot or
destination, `Feedback`), `Group` (mode, `Frame`, route, standoff, `Style`, arrival policy,
revision), `Contact` (obstacle or traffic, pose, proxy, margin, age, uncertainty),
proxy spheres and waypoints.

**Outputs**: one `Guidance` per agent in ascending id (`guidance.h`), a `Result`
(`report.h`), and in the `Workspace` one `GroupReport` per group, the membership `Event`s
of the tick and optional `AgentDebug` records.

**Committed or rejected.** A tick is rejected only for the causes in `Problem`
(`status.h`). Everything else is handled per agent inside a committed tick.

| Situation | Outcome |
|---|---|
| NaN or infinity where a finite number is required; `dt <= 0`; `dt`, seed or frame revision differing from Memory; tick not after Memory's; Memory version mismatch; `previous` and `next` aliased; snapshot age negative or above `max_snapshot_age`; latency beyond `max_latency_ticks`; an entity id equal to `no_id`; duplicate id within a kind; non-unit quaternion; non-positive radius; proxy or route range outside its array; a proxy sphere reaching beyond its owner's bounding radius; any Ability, Style, Config, agent, group, contact or waypoint field out of its documented range; any magnitude above 1e12 | **Rejected**, `TickStatus::InvalidInput` |
| More agents or groups than Memory holds; workspace unbound or bound for smaller limits; fewer output slots than agents | **Rejected**, `TickStatus::CapacityExceeded`, `Result::required` filled |
| Agent names a group that is not in the snapshot; frame anchor not in the snapshot; `Frame::valid == false` | Committed. `Status::MissingTarget`; the agent coasts under protection. Never steered to the origin. |
| Frame track older than `max_target_age` | Committed. `Status::StaleTarget`; same motion. |
| Active agent with no group and no destination | Committed. `Status::Valid`, `Reason::NoGoal`; coasts under protection. |
| `Ability::authority == 0` or pilot reports `NoControl`; `Uncontrolled`; `Excluded` | Committed. `OrderKind::None`, `Status::NoControl`. Counts as traffic unless `Excluded`. |
| Coincident centres; separation already lost; no safe manoeuvre | Committed. `Status::UnavoidableConflict`, a finite order within the acceleration cap, `host_assist`, `time_to_violation`. |
| No progress | Committed. `Waiting`, then `Blocked` with `host_assist`; group `corridor_blocked` / `needs_new_route`. |
| Pilot saturated, low achieved acceleration, tracking error | Committed. `LimitedAuthority`; planning limits reduced. |
| Empty group; no agents at all; a single agent | Committed normally. |

A rejected tick writes nothing to `output`, assigns `next = previous`, and leaves the
workspace reports as they were. `Result` names the first problem in canonical order, its
entity and id, and the total count; `validate()` lists up to 32.

What a rejection costs: `step()` sorts ids in its workspace, O(n log n). When the workspace
is too small to be laid out for the snapshot there is nothing to sort in; up to 1024
entities of a kind are then walked by selection (exact, about a millisecond), and a larger
array that is not in id order is walked once as given: every entity is checked, duplicate
ids are seen only between neighbours, so the total count may differ from `validate()`'s
while the first problem (capacity) and the status do not. Before, that case cost O(n²):
100,000 agents with descending ids took 99 s to refuse (`tests/test_oversized_snapshot.cpp`).
`validate()` writes nowhere and still costs O(n²) for an array that is not in id order.

Canonical order: clock, config, memory, capacity (Memory, then workspace and output),
duplicate and invalid ids, then agents, groups and contacts by ascending id, then waypoints
and proxy spheres by index. There is one report per distinct (problem, entity, id), and the
count counts reports, not bad fields. Aliased Memory is visible to `step()` only and is
named ahead of everything else. Details that the headers now state:

- Every double must be finite, used or not (an unused NaN could still reach a hash), except
  the three documented to accept infinity. A `Frame` behind an anchor or with
  `valid == false` is checked for finiteness only.
- Uncontrolled and Excluded agents may have zero `Ability` limits; Active agents need them
  positive, and `LatencyTooLong` applies to Active agents only.
- A snapshot age that alone needs more than `max_latency_ticks` periods is
  `LatencyTooLong` on the clock. With dt 0.05 that is any age above 0.2 s, so the default
  `max_snapshot_age` of 0.25 s is never the binding limit at that rate.
- A Memory whose counts exceed its capacity is `MemoryVersionMismatch` and is not read.
- `TooManyAgents` and `TooManyGroups` are reported against `Entity::Memory`.
- The workspace must be bound for at least as many agents as `previous` holds, because each
  one that left produces a `Disappeared` event (`Result::required` says so).

---

## 3. One tick

`step.cpp` only orchestrates. Steps 1 and 2 have no effects; from step 3 on the tick is
certain to commit.

1. **Reject early**: aliased Memory.
2. **Validate** everything (`checks.h`, `check_snapshot`: the same function `validate()`
   is), capacity and storage included. Ids are sorted into index arrays in the workspace;
   every later loop runs in ascending id. The only thing written before the tick is certain
   to commit is that id-order scratch, which lies apart from the reports.
3. **Resolve** (`resolve.h`): contacts and tracks advanced to the decision instant by their
   age; frames and anchors looked up; group centroids.
4. **Membership** (`membership.h`): each agent's memory is carried by id into `next`;
   differences become events.
5. **Per agent**: execution feedback, target, planning limits; then, for everyone from the
   state the tick began with, whether its station has to be given up for a body that will
   not go round it (`giveway.h`, section 4.12); then the *remainder of its last plan* as a
   path (`path.h`) and the stall ladder.
6. **Preferences** (`preferred.h`), from snapshot states only, so their order is irrelevant.
7. **Selection** (`select.h`), sequential in decision order. The only step where one
   agent's result feeds another's.
8. **Orders and plans** (`orders.h`), arrival latches.
9. **Reports** (`diagnostics.h`), debug records, Memory header.

---

## 4. Algorithm

Notation: `dt` coordination period (0.05 s). For agent *i*: position **p**, velocity **v**,
proxy radius *r*, rest velocity **w**, guided point **p** + R **c**. Fractions `f_*` are in
`Config::safety`.

### 4.1 Planning limits (`planning_limits.h`)

With scale *s* = `Ability::authority` × the remembered authority scale:

| Quantity | Formula | school.json |
|---|---|---|
| speed cap | `speed_fraction` · `max_speed` · *s* | 0.95 · 14 = 13.3 m/s |
| planning acceleration *a* | `acceleration_fraction` · `max_acceleration` · *s* | 0.90 · 2 = 1.8 m/s² |
| contingency brake *b* | `contingency_brake_fraction` · `max_braking` · *s*; with axis limits the smallest of `max_braking` and the six faces of the box in its place | 0.85 · 2 = 1.7 m/s² |
| arrival brake *b_arr* | `arrival_brake_fraction` · `max_braking` · *s* | 0.60 · 2 = 1.2 m/s² |
| latency ticks | ceil((`command_latency` + `snapshot_age`) / dt − 1e-9), at most 4 | 0 |

The 1e-9 keeps a delay of a whole number of ticks from rounding up to the next one
(0.35 / 0.05 is 7.000000000000001); validation compares the same expression. The speed cap
is relative to the rest velocity. A reported stopping distance *d* > 0 lowers the
contingency brake to at most |**v** − **w**|² / (2 *d*), but not below `Authority::floor`
of its nominal value, so the brake stays positive near rest; a pilot whose estimate includes
reaction lag sits on that floor at low speed. Guidance therefore never orders
more than 1.8 m/s² or plans faster than 13.3 m/s against hard limits of 2 and 14; the
difference is the margin for discretisation and tracking.

Attainable acceleration along a unit direction **d**, with **h** the unit of **v** − **w**
and *c* = **d**·**h**: `max_acceleration` if *c* ≥ 0, else
1 / sqrt((*c*/`max_braking`)² + (1 − *c*²)/`max_acceleration`²); with axis limits, also no
more than the body-axis box allows along **d**. Candidates are shortened to this, never
turned; the speed limit is applied first and the shortening second, because limiting the
speed can tilt an acceleration slightly and shortening cannot break the speed bound.

A commit lasts a whole period, and the heading turns during it. For a body that brakes
harder than it accelerates that matters: braking brings the heading round toward the
acceleration, and what began as braking at up to `max_braking` ends, past rest, as
acceleration the body only has `max_acceleration` for. A candidate is therefore shortened
until it is attainable at the heading the period *ends* with (`sustained_acceleration`:
along a fixed direction the limit only falls as the heading comes round; found by 20
bisection steps; an acceleration that ends the period exactly at rest keeps the braking
limit). For a body with `max_braking` ≤ `max_acceleration` this is the plain clamp, bit for
bit.

The expiry brake has one magnitude and acts against whatever the velocity is when an order
runs out, so with a body-axis box it is planned with the smallest face of the box: that is
attainable in every direction. A strongly lopsided box therefore brakes, and arrives, as
its weakest axis allows.

`Guidance::acceleration_cap` is the largest of the planning acceleration, the planning
share of the braking (`acceleration_fraction` · `max_braking` · *s*, which a commit against
the motion may use) and the fallback brake, so neither a commit nor the expiry branch is
cut back by a pilot that enforces the cap.

The `brake` candidate (a Stop order) commits at the contingency brake itself and is not
shortened to the planning share of the acceleration, as the remainder of a kept plan is
not. `acceleration_fraction` and `contingency_brake_fraction` are independent, and with
the first below the second a shortened commit was a slower brake than the one the Stop
order prescribes from second 0: with 0.5 and 0.85 the body was 8.75e-4 m from the planned
position after every Stop tick (`tests/test_stop_brake_rate.cpp`). With the defaults (0.90
and 0.85) nothing was shortened and nothing changes.

### 4.2 Targets and the rest velocity (`resolve.h`)

A grouped agent's target is its slot in the group frame (origin **p_F**, velocity **v_F**,
acceleration **a_F**, orientation R_F, angular velocity **ω**):

    position      p_F + R_F s
    velocity      v_F + ω × R_F s
    acceleration  a_F + ω × (ω × R_F s)
    rest velocity v_F

`s` is `Agent::slot`, or without one the *virtual slot* captured when the leg began: the
agent's offset from the group centroid (School, Formation), or `standoff` along its own
bearing from the frame origin (Escort). The offset is that of the guided point, and it is
latched only for a guided agent. An ungrouped agent with a destination targets that fixed
point with rest velocity zero. A missing anchor, an invalid or stale track or an unknown
group never yields a target position. An agent the frame is anchored to must not itself be
a member of an Escort group (it would chase a station `standoff` away from itself).

The **rest velocity** is what "stopped" means for an agent: the velocity its contingency
brakes to. Escorts brake to their leader's velocity, not to zero. It is remembered with the
plan; a new one is adopted only through section 4.7, step 4.

### 4.3 Preferred velocity (`preferred.h`)

Built from the snapshot alone. Later steps override earlier ones.

1. **Cruise speed** = min(speed cap × trait speed factor, `Style::cruise_speed`, waypoint
   speed cap, leg cap). The **leg cap** is sqrt(2 · *b_arr* · `brake_leg_fraction` · *L*)
   with *L* the longest distance to the target seen on this leg: braking may take at most a
   fifth of the leg, the rest is room to turn. For a full-authority agent on a 500 m leg it
   is 15.5 m/s and does not bind. For an agent limited to 0.5 m/s² it is 7.75 m/s. This is
   what makes a weak agent fly slower without a special case.
2. **Goal.** With **e** the unit vector to the aim point (next waypoint, or the target) and
   *d* the distance, on the final leg

       s(d)   = sqrt(2 b_arr d + (b_arr T)²) − b_arr T,     T = 1 / Style::stiffness
       v_goal = v_target + e · min(cruise, s(d))
       a_ff   = a_target − e · s b_arr / (s + b_arr T)      while s(d) < cruise

   `s(d)` is constant deceleration far out and `d / T` (an exponential settle) near the
   slot; its implied deceleration is below *b_arr* everywhere. The feedforward is its exact
   derivative, so the curve is tracked without lag.
3. **Style** (`flock.h`): cohesion, alignment and separation over same-group neighbours
   within `neighbor_range`, each bounded by a quarter of cruise, scaled by
   (1 − `rigidity`) and by the berth fade; plus the seeded lane offset on the aim.
   Cohesion uses positions relative to the slots (blended by 1 − fade in a school);
   separation always uses real distances, since slot-relative separation would see an
   on-station formation as coincident.
4. **Stall sidestep** (section 4.9), if the ladder has reached it and the agent has not given
   up; never faster than step 2 asks it to fly at its aim.
5. **Corridor**: held inside the route corridor (`route.h`). The corridor is a pull, not a
   wall: from 0.9 of the radius the part of the preferred velocity that leads outward is
   limited to the arrival curve onto the wall, and outside the radius the preference leads
   back in. On its own that does not keep a corridor through a turn (an agent arriving at
   a waypoint at cruise overshot the next run by several radii and was brought back
   afterwards), so step 2 slows for the turn. On a run that ends at a waypoint whose next
   run has a corridor of radius *R*, with θ the angle between the agent's heading and the
   next run and *room* = 0.9 *R* − (the distance of the member's lane from the next run's
   axis), at least 0.1 *R*:

       θ ≤ 90°:  v_turn = s_x(room) / sin θ,   s_x the arrival curve with b_arr cos(θ/2)
       θ > 90°:  v_turn = s_x(room),           with b_arr / sqrt((4 sin²(θ/2) cos(θ/2))² + (cos²θ / sin(θ/2))²)

   which is the entry speed whose swing beyond the next axis, turning as hard as *b_arr*
   allows and with the response lag, is *room*. The speed on the run is
   min(cruise, s(d + d_turn)), with *d* the distance to where the waypoint counts as
   reached and s(d_turn) = v_turn, and the same feedforward as an arrival; the order's
   reason is `CorridorLimit` while it slows. A waypoint counts as reached within
   min(spacing, corridor radius) of the member's aim, but no earlier than where a turn
   there starts inside the next corridor (√(0.81 R² − lane²) / sin θ), or at the plane
   across the run at the aim. The final leg has no corridor and is not slowed for.
   An agent that is nevertheless outside the corridor of its run (past the run's start and
   further than the radius from its axis: it joined the route from the side, came to a
   turn too fast to slow for it, or was pushed out by avoidance) is steered back in, its
   order's reason is `RouteBlocked`, not `CorridorLimit`, and its group reports
   `needs_new_route` until it is inside again.
6. **Detour** (`detour.h`), last so that style cannot steer back in. For an obstacle at rest
   in the agent's rest frame, centre offset **c**, with

       ρ = R_obstacle + r + min_surface_gap + margin + tracking_tolerance
           + detour_margin · trait

   the obstacle blocks if the segment from the guided point to the aim passes within ρ of
   its centre. If the preferred direction then lies inside the tangent cone
   (**v̂**·**ĉ** > cos θ, sin θ = ρ/|**c**|) it is replaced by

       ĉ cos θ + n̂ sin θ,      n̂ = unit(m × c)

   where **m** is the latched unit normal of the detour plane. **m** is chosen once per
   pass: toward the side the agent's own aim line passes on; else away from the group
   centroid; else its lateral axis; else a hashed direction. Because the plane, not a side
   vector, is latched, the direction turns smoothly all the way round. Up to
   `max_detour_passes` obstacles are chained; beyond that, or if the tangent leaves the
   corridor, the group reports `needs_new_route`. Speed is never changed by the detour.
   An obstacle with a compound proxy blocks only if the segment also comes within the same
   distance of the surface of one of its spheres; a berth counts as inside its keep-out on
   the same terms (section 4.5).
   An aim beside an obstacle is led to, not given up. If ρ contained the aim nothing could
   be routed to it, and until this was changed nothing was: the detour was switched off,
   the agent flew straight at the aim and the selection alone turned it (a lone agent
   bound for a point 4 m behind a 10 m obstacle changed between `avoid` and `transit` 39
   to 49 times on the way in and never reported `Detour`). An aim just outside ρ was worse
   off: an agent comes round at ρ a few centimetres wide of it, has the aim on its inside,
   is turned along the tangent again and flies past (a berth 0.05 m outside ρ was never
   reached and the agent ended `Blocked`). So for an aim at distance *d* from the centre of
   a one-sphere obstacle, with *d* below ρ + `detour_release` and not below the parked
   distance

       R_obstacle + r + min_surface_gap + margin + tracking_tolerance + hold allowance

   (ρ without the detour margin, plus what a holding agent is allowed about its slot,
   section 4.10; 2 m of surface gap with the defaults), the agent is routed round that
   obstacle at min(ρ, *d*), and the obstacle blocks only while the straight line to the
   aim comes within max(parked distance, *d* − `detour_release`) of the centre (a further
   `detour_release` less before it is latched). From where the line is clear the agent
   flies straight in, never nearer to the obstacle than its berth is. Flown from behind a
   10 m obstacle with a 1 m agent, head-on and from 20 m to the side
   (`tests/test_keepout_report.cpp`): berths 2.3 m to 5.5 m clear are all reached and held,
   with `Phase::Detour` on the way round.

   An aim nearer than the parked distance cannot be held. The preference is then left
   alone, the order's reason is `GoalInsideKeepOut` from the first tick and the group
   reports `needs_new_route`; the same goes for an aim inside ρ of a compound obstacle's
   spheres, which is not routed to. A berth between the parked distance and ρ (2 m to
   5.25 m clear with the defaults: a station beside a hull) is flown to and held like any
   other and nothing is reported; only if the agent stalls short of it do its `Waiting`
   and `Blocked` orders give `GoalInsideKeepOut` as the reason and the group report
   `needs_new_route`, until progress resumes. (Flown head-on at a 10 m obstacle with a 1 m
   agent: berths 1.7 to 1.9 m clear are reported from the first tick; at 2.0 and 2.1 m the
   agent stalls about 1.5 m short and reports from then on; from 2.2 m it arrives, with at
   most 17 ticks of `Waiting` on the way in up to 2.4 m and none from 2.5 m. From behind
   the obstacle it waits close to its berth for up to 31 ticks at 2.3 m to 2.7 m clear,
   and reports for as long; from 2.9 m it does not.) Before the report was
   corrected, ρ alone decided: a berth 3 m clear was held with `ready` and
   `needs_new_route` both true on every tick and `GoalInsideKeepOut` on its Hold orders. A
   member that has arrived raises no route flag, and `needs_new_route` is never true
   together with `ready`.
   An agent already inside ρ is steered along unit(**n̂** − *k* **ĉ**) with *k* growing from
   0 at the surface to 0.5 once the detour margin is used up, so grazing the sphere does
   not kick the heading.
7. **Cap** to the cruise speed relative to the rest velocity.

**Round taken berths** (`berth.h`). The aim of step 2 is the berth itself only while the
straight line to it is open. A holder is certified as its body plus the hold allowance
(4.10) and a mover keeps the required gap from that: in the benchmark's school (12 m pitch,
3.3 m bodies) the centres of a mover and a holder stay 8.85 m apart or more (two radii,
0.75 m of hold allowance, 1.5 m required between two agents), and the widest opening of
the lattice, the middle of four berths, is 8.49 m from each. There is no way *through* a
block of held berths. An agent that flew straight at a berth behind such a block
stopped in front of it, or in a pocket inside it, and stayed `Blocked` (section 12, risk
21). On its final leg, and not while giving way or holding, an agent therefore tests its
line against the berths of the agents it shares a rest frame with:

- A berth is *taken* if its owner holds it or has less far to go to it than the agent has
  to its own. A taken berth closes the line over the part that is still to be flown when
  its owner arrives (all of it for a holder), within b + `detour_release` of the berth, b
  being both radii, the owner's hold allowance and the pair's required gap. Owners whose
  group still has a route to fly do not count until they hold.
- If the line is closed, a route is laid: straight out along a direction *u* to the plane
  P(*u*) that lies b + `detour_margin` beyond every taken berth near its own, on along *n*
  to P(*n*), across that plane to the *gate* straight out from the berth, and in along
  −*n*. Directions on offer are the six axes of the group frame, away from each of the six
  taken berths nearest its own, away from those together, and away from the taken berths
  it is itself too close to; *n* must be one along which the berth is open (b + 2
  `detour_release` from every taken berth, lowered to what the pitch allows).
- The route of least cost is flown: its length, with the way out counted five times over,
  and the second leg as well when the route passes among berths that are being taken or
  the lanes their owners still have to fly. The way out need only be clear of berths that
  are *held*: an agent that is already among berths that are filling up is led out of
  them by the shortest way that is still open, not left to wait until it is shut in. The
  approach axis of the last tick is kept unless another route costs less than four fifths.
- The aim is the furthest point of the route that can be flown to in a straight line with
  room to spare; the arrival curve runs on the whole way that is left; phase and reason
  are `Detour`. When the line to the berth is open again the route is over.

This is preference only. The selection checks every body as before; no check, tier or gap
depends on it, and an agent whose berth has no open direction at all (enclosed on every
side) is left to its straight preference and the stall ladder: it stops outside, reports
`Blocked` with `host_assist` and names the holder in its way. It reads states, targets and
the `holding` flags the tick began with, never a decision of the same tick, so it does not
depend on processing order (`crowded.shuffled_88` flies crowded-88 with the snapshot
arrays shuffled every tick, to the same hash). Storage is on the stack; nothing is
allocated. Memory keeps three small things per agent: the latch of the line test, the
approach axis, and by how much the route is longer than the straight line, which the
stall ladder adds to what is left to fly (4.9) so that the way out of a block is not
counted as a stall. Tests: `tests/test_berth_route.cpp` (a berth behind a held block of 26
is reached round it; an enclosed one is reported) and the `crowded.*` flights.

An agent with no goal, or with a stale or missing target, prefers exactly its present
velocity; none of the steps above is applied. The leg cap is never below the slot's own
speed relative to the rest velocity. On a route, the run to waypoint 0 starts where the
frame origin would be with the agent on station (Memory has no leg-start field), and its
corridor does not bind before waypoint 0. A waypoint's speed cap outlasts the moment the
aim moves on: it holds, as the lower of it and the next run's cap, until the member is
through the plane at the waypoint that halves the turn there (normal: the sum of the unit
directions of the two runs; where a lane beside one run meets the same lane beside the
next). As first written the cap went with the aim, which moves on a spacing before the
waypoint and for a trailing member a slot offset earlier still: four members on a run
capped at 5 m/s were let go 12 m and 23 m short of it and passed it at 10.5 m/s (now
4.99 m/s; `tests/test_waypoint_cap.cpp`). The first run has no stable direction (the
"frame origin" it starts from passes the waypoint before a trailing member does and the
direction reverses), so at waypoint 0 the plane across the run that follows is used alone:
exact on a straight route, and at a turn there a member on the inside of the turn loses
the cap when its aim moves on. Corridors still go with the aim. While a waypoint is still ahead the stall ladder
measures progress against that waypoint, not against the final target (section 4.9), and
reaching it starts the record afresh.

**Variation** (`hashing.h`) is a pure function of (seed, id): cruise −6 % to 0, response
±20 %, spacing ±15 %, detour margin 0 to +25 %, lane offset up to spacing/4, all times
`Style::variation` and the berth fade (smoothstep from `berth_outer` to `berth_inner`).
Speed variation is deliberately one-sided and small: a faster follower closing on its
leader would cause needless overtaking. There is no per-tick noise anywhere.

### 4.4 Orders and paths (`guidance.h`, `pilot.h`, `path.h`)

An order is a reference motion. In seconds since the pilot received it:

    [0, commit_time)        accelerate at `acceleration` from `velocity`       (Velocity)
    [commit_time, expiry)   hold the velocity reached (Velocity, Coast) or keep station (Hold)
    [expiry, ...)           brake to `rest_velocity` at `fallback_brake`, then keep it
    expiry = (valid_until_tick − issued_tick) · dt

`Stop` is the last branch from second 0. `reference()` in `pilot.h` evaluates this; it is
the single definition of what an order means.

The **contingency path** of a candidate is exactly that motion, written as constant
acceleration segments: orders still in flight (one per latency tick), the candidate's
acceleration for `dt`, a hold of `order_grace_ticks`·dt plus the response delay, a straight
brake to the rest velocity, then the rest velocity for ever. Expiry is counted from
receipt, so with *L* latency ticks the body brakes at issue + *L* + 1 + grace ticks, and
the plan in Memory is read the same way on later ticks: `brake_tick` is the order's
`valid_until_tick`, and the remainder of the plan brakes at `brake_tick` + *L*
(`plan_brake_tick` in `path.h`; *L* is `schedule_count` − 1). As first integrated the
remainder braked at `brake_tick` itself, *L* ticks before the body, and dropped the
accelerations still in flight after that time. A candidate was certified with the right
brake-out, but from the next tick every other agent planned against one that stopped
speed × *L* × dt short of where the body would stop: 2.65 m at cruise with four ticks
(55.03 m flown to rest, 52.38 m in the remainder). Two crossing agents, one with 0.2 s of
latency, comfort off, coordination stopped at 15.0 s, came to rest 1.12 m apart where 1.5 m
is claimed. The remainder now equals the flight to 1e-2 m at 0, 2 and 4 latency ticks, and
over 18,000 such stops for each of the three the smallest gap is 1.511 m
(tests `[latency]`). The **intent path** is what
the agent means to do: the same start, then straight to its intent velocity at the planning
acceleration, then hold it, and **stop for the target**: an agent with a goal holds the
intent velocity for

    max(0, (L − s²/(2 b_arr)) / s)

(*L* the distance left to the target after the ramp, *s* the speed relative to the target)
and then brakes straight to the target's velocity at the arrival brake (`IntentStop` in
`path.h`). The intent is therefore as long as the way that is left: aimed at the berth it
ends on it, aimed elsewhere it ends as far out as the berth is. Without the stop (the
frozen design) an intent carried its velocity on for the whole anticipation time, at least
4 s, so 10 m from a berth it overran the berth by more than its own distance, and every
pair of agents converging on neighbouring berths was predicted to collide beyond them.
Check N then turned the arrival curve down for conflicts nobody meant to fly; this was the
cause of the wedged berth entries of the first flight (section 15). Both paths are exact
for an acceleration-limited point mass, so the reference host reproduces what was checked
to rounding.

### 4.5 Required separation (`select.h`)

Surface gap a pair must keep:

    required = min_surface_gap + Contact::margin + tracking_tolerance per guided agent

For two school drones that is 1 + 0.25 + 0.25 = 1.5 m, a centre distance of 8.1 m. The
comfort gap is `required + comfort_margin + closing_time_margin · closing speed`.
A holding agent's radius is enlarged by `hold_allowance_factor · position_tolerance`
(0.75 m). Traffic radii grow by `velocity_uncertainty · t + acceleration_bound · t²/2`.

All gaps come from `sweep()` (`sweep.h`): time is cut at every segment boundary of either
path; unaccelerated pieces are solved exactly; a curved piece of length *h* is bounded
below by its chord distance (the brief's formula, minimum of |**r0** + *t*(**r1** − **r0**)|)
minus |**a_rel**| *h*²/8, and halved until that shows the required gap or the error is
under `sweep_tolerance` (5 mm). The bound is one-sided: a sweep may call a clear pair a
conflict, never the reverse. What a result promises: the gap is never above the true
minimum; when it is below the gap asked for it is within the tolerance of the true minimum;
when the pair is clear it is only a lower bound. Selection therefore sweeps intents against
the comfort gap wherever it uses the value.

**Growing radii.** A radius sum *R*(t) that grows across a piece is minimised together
with the chord: with *R* convex (`acceleration_bound` ≥ 0) it lies under its secant, so the
gap on the piece is at least |**r0** + *u*(**r1** − **r0**)| − (*R*(t0) + *u*(*R*(t1) − *R*(t0)))
minus the chord error, whose minimum over *u* has a closed form, and the bound is within
2 × chord error + `acceleration_bound` · *h*²/8 of the truth. Where *R* grows at least as
fast as the two centres can approach anywhere on the piece, the gap does not increase
across it and its minimum is the value at the end, exactly, in one evaluation; the instant
at which it is first below the gap asked for is found by bisection. So a linear growth
costs no refinement however fast it is, a quadratic one only before *t* = relative speed /
`acceleration_bound`, and the cost of a sweep does not depend on the uncertainty a host
declares. As first integrated the bound was (smallest chord distance) − (largest radius of
the piece) and the whole variation of the radius was charged to the error: a piece was
halved until growth × *h* was under 5 mm, a cost proportional to growth / tolerance that
only the depth limit of 40 halvings ended. One agent and one `Traffic` contact with
`velocity_uncertainty` 1e12, which validation accepts, did not return from `step()`;
thirty agents and one contact with `acceleration_bound` 20 did not finish a tick in 100 s,
and with `velocity_uncertainty` 30 the slowest tick took 0.61 s. Those ticks now take
0.2 ms, 5 ms and 4 ms (tests `[growth]`, which also check the new bound against sampling
for growths up to 1e12). Results differ from the old bound by less than the tolerance
wherever a radius grows; of the acceptance flights only the three ballistic scenes of A03
have such a body (an uncontrolled agent, 0.25 m/s), and their state hashes changed
(section 15). A shrinking radius sum, which nothing in the library produces, is swept with
the old bound. Over
an infinite interval, tails with relative speed below 1e-9 m/s are at relative rest (two
brake-outs to one rest velocity end equal only to rounding), and a radius sum that grows
for ever reports a lost gap, so uncertain movers are always given a finite horizon.
Tolerances below 1e-6 m are served at 1e-6 m.

**Compound proxies.** A body given with proxy spheres is the union of those spheres, fixed
to it at the attitude of the snapshot (`Proxy`, `types.h`); a range may be shared by many
bodies of one shape. Its bounding radius must hold every sphere, or the snapshot is
rejected (`ProxyRangeInvalid` for the owner). Checks I, F and N, the limiting gap an order
reports and the present gap of the comfort term all use the spheres (`pair_sweep` in
`select.cpp`): the bounding spheres are swept first, and only when they do not show the gap
asked for *with two sweep tolerances to spare* is the pair swept sphere by sphere
(`sweep_spheres`), each sphere riding its body's path at its fixed offset with whatever the
path's radius carries beyond the proxy (hold allowance, growth accrued over a contact's
age). That shortcut is result-neutral: the spheres lie inside the bounding spheres, so each
pair then truly has the gap plus two tolerances, and a sweep of such a pair reports it
clear. The selection tests run a scene of rods and a dumbbell with every cull on and with
all of them off and require identical decisions and Memory. A scene of plain spheres never
enters the second stage and is decided bit for bit as before (the A01 state hashes did not
change). The spheres of the two bodies of a pair are turned into reference axes in
workspace scratch when they are needed (two `SphereAt` per snapshot sphere).

Limits of this, stated: a body with a non-zero angular velocity is its bounding sphere (its
spheres would not stay where the snapshot has them); an agent that turns between ticks is
re-checked at its new attitude on the next tick, so a turn can cost a certified plan
(assumption 4 of section 5). Passing sides, tangent candidates, the side-latch test and the
flock terms still see the bounding sphere. The detour treats a compound obstacle as blocking
only when the line to the aim comes within its detour distance of one of the spheres; it
then turns the preference along the tangent of the *bounding* sphere until the line clears
the spheres again (section 4.3). There is no route search through a compound body.

Realised (tests `[compound][flight]`, reference pilot, 60 Hz, the host's chord check per
sphere pair): a drone flies a straight line 12 m above the bar of a dumbbell (two 12 m
balls 80 m apart, bounding radius 52 m) with 7.20 m to the bar, 40 m inside the bounding
sphere, where the same obstacle given as a plain sphere sends it more than 40 m round; with
the dumbbell turned a quarter the open and the blocked line change places; a line 4 m above
the bar is turned out and climbs over the bar; two rods (bounding radius 6.5 m) pass head-on
10 m apart with 7.00 m between their surfaces and no deviation, where as plain spheres they
make room; a rod arrives and holds at a berth 16 m above the bar.

### 4.6 Candidates (`candidates.h`)

Fixed indices; ties go to the lower index.

| Index | Candidate | Acceleration | Intent velocity |
|---|---|---|---|
| 0 | hold | none; rides its slot | slot velocity |
| 1 | preferred | *a_ff* + (**v_pref** − **v**)/response time; exactly 0 inside the coast deadband | **v_pref** |
| 2 | repeat | (last tick's intent − **v**)/response time | last tick's |
| 3 | coast | 0 | **v** |
| 4 | brake | straight toward **w** at *b* | **w** |
| 5 | keep | the remainder of the last certified plan | what it flies: **v** while coasting, **w** once braking |
| 6, 7 | tangent | toward a velocity that passes the limiter on the latched side at the comfort distance, widened by what the ramp onto it costs | that velocity |
| 8–15 | nudge | preferred ± `nudge_fraction`·*a* along e2, e3 and diagonals | **v_pref** + nudge · `intent_time` |
| 16–21 | axis | ±*a* along e1, e2, e3 | **v** + acc · `intent_time` |
| 22–29 | corner | *a* along (±e1 ± e2 ± e3)/√3 | likewise |

e1 is the preferred heading relative to the rest frame, e2 the agent's persistent lateral
axis made perpendicular to it, e3 their cross product. No world axis is used. Every
acceleration is shortened to what is attainable and to the speed cap before evaluation.
`repeat` and the change term of the cost are the anti-chatter measures; `tangent` gives a
continuous, non-quantised way round a neighbour. `repeat` is absent on the tick after
`keep` was chosen. `keep` announces what it flies and not last tick's intent: an intent
announced again every tick and never flown would pass check N for nothing. For the same
reason `repeat` flies toward the intent it repeats instead of copying last tick's
acceleration (the frozen design): a copied coast kept an intent the velocity had long left,
and passed check N on the strength of it tick after tick. Every candidate's intent,
`keep`'s included, is built from what the candidate flies (the integrated code had `keep`
reuse the remembered intent path). A tangent is laid round the velocity the limiter's
intent has when the two are closest, not the velocity that intent ends with, which is zero
for an agent that stops at its berth. The orders still in flight are defined once, by
`in_flight_schedule` in `path.h`.

### 4.7 Checks, tiers and selection (`select.h`)

Each candidate is predicted against every other body. Three checks:

- **I (invariant).** Its contingency against the contingency of every cooperating agent
  with *the same rest velocity*, and against every obstacle at rest in that frame, for all
  time. A new contingency must show the required gap plus two sweep tolerances; `keep`
  must show the required gap only. The difference is the sweep's own one-sided error, so a
  plan certified once still passes when it is swept again a tick later. The margin is owed
  to the sweep's contract (a later sweep of the same path, cut into other pieces, may
  report up to two tolerances less); no flight is known in which a plan certified without
  it was then lost. Tests `[certify]` pin its size and sign at the boundary (a body at rest
  5 mm inside the margin is refused as a new plan and accepted as a kept one; one 5 mm
  short of the required gap is refused as both) and sweep the remainders of 284 plans
  certified within millimetres of the limit, 39,760 times, without losing one. Before
  them the margin could be set to zero, or subtracted, with every test passing; subtracted,
  the A01 crossing flew at 2.804 m instead of 3.048 m.
  A pair the sweep does not show clear is asked once more, by projection (`projected_gap`,
  `sweep.h`): the relative position along the direction in which the two are apart now is
  a parabola on every piece and never longer than the distance itself, so its minimum is a
  lower bound of the gap with no sweep error in it. It decides nothing but the pair that is
  close and parts. The sweep reports the first tick of such a manoeuvre up to half a
  millimetre short; two agents that had stopped for one another 0.4 mm outside the certified
  gap (crowded-240, shifted by 1 mm: 1021 and 2060, 1.5104 m apart where 1.51 m is asked)
  failed check I with every order but "stay", straight apart included, and stood there for
  the rest of the run. The gap asked is the same (tests `[geometry][sweep]` "projected_gap is
  a lower bound", `[certify]` "a pair at rest at the certified gap can still move apart").
- **F (clean stop).** Its contingency against traffic, uncontrolled agents, moving
  obstacles and cooperating agents with a *different* rest velocity, until
  `traffic_dwell` after both have come to rest (at most `max_horizon`). The gap asked is
  the required gap, except from a body that keeps moving when flying on is seen to stay
  further from it than that ("the stop that is the closer call", below).
- **N (intent).** Its intent against the other's intent over the pair's anticipation time

      τ = anticipation_min + c / (2 η a_pair),   at most anticipation_max

  with *c* the closing speed, η = `anticipation_brake_fraction` and *a_pair* the weaker
  party's planning acceleration divided by its share. A reaction time plus the time to
  brake the closing speed: faster closing and weaker agents look further ahead, and slowly
  converging lanes are not throttled (head-on at 16 m/s: 7.2 s, 115 m; lanes merging at
  2.6 m/s: 4.5 s).

What an agent assumes about another body:

| Other body | Checks I / F use | Check N uses |
|---|---|---|
| Cooperating agent earlier in decision order | the contingency it just chose | the intent it just chose |
| Cooperating agent later in decision order | the remainder of its last contingency | its last intent |
| Agent with no plan yet (fresh Memory, just appeared) | brake now to its rest velocity | once it has decided, what it chose; before that its preference: straight to its preferred velocity at the planning acceleration, then as any intent (`first_intent`) |
| Holding agent | a ball of radius *r* + allowance riding its slot | the same; it takes no share |
| Uncontrolled agent | constant velocity, radius growing at `uncontrolled_uncertainty` | the same |
| Traffic contact | constant velocity, growing radius | the same |
| Obstacle | its exact motion | the same |

Tiers, best first:

| Tier | I | F | N | Meaning | Status |
|---|---|---|---|---|---|
| 0 | ✓ | ✓ | ✓ | clear | Valid |
| 1 | ✓ | ✗ | ✓ | flying through is predicted clear, an emergency stop would not be | Valid, `NoCleanStop` |
| 2 | ✓ | ✓ | ✗ | safe to stop; must correct course later | Valid |
| 3 | ✓ | ✗ | ✗ | predicted conflict with traffic | `UnavoidableConflict`, `ConflictImminent` |
| 4 | ✗ | | | certified separation lost | `UnavoidableConflict`, `InvariantLost` (`ConflictImminent` when the limiting body is a contact) |

Preferring tier 0 over tier 1 is what keeps an agent from parking in a crossing vessel's
path: when a clean stop short of it exists, that is chosen.

**The stop that is the closer call.** Taken alone, that preference turns against its
purpose in front of the track of a vessel that is still seconds away. For as long as the
brake-out of flying on would end on the track inside the dwell time, every candidate that
flies on is tier 1, and the one clean stop left is to brake now and stand at the track's
edge: at the bare required gap, on nothing but the prediction of the vessel's track, while
the agent would have been across long before it (measured, section 9). So the preferred
manoeuvre, which is always predicted first, sets what a stop has to offer. If it is tier 1,
then for every check F body that it has no clean stop from and that is still moving
relative to the agent's rest velocity once both contingencies have run out, the preferred
*intent* is swept against that body's announced motion over the check F horizon. With G the
gap flying on keeps over that time, a contingency counts as a clean stop from that body
only if it keeps

    min(G − 4 sweep tolerances, comfort gap), and never less than the required gap.

A stop that comes closer to the vessel than the flight it replaces is then tier 1 like the
flight, and the two are ranked by cost: the agent flies on. What does not change:

- check I, the tiers and their order, and so everything section 5 claims;
- an obstacle, a hovering contact, any body at rest relative to the agent's rest velocity:
  a stop short of it is clear of it for good, whatever the gap, and stays tier 0;
- a stop that does keep its distance (the comfort gap, or as much as the flight keeps): it
  is tier 0 and wins as before;
- a vessel on a collision course: where flying on is itself predicted inside the required
  gap, within the anticipation time (check N, tier 2 or 3) or later within the check F
  horizon (G below the required gap), stops are judged at the required gap as before and
  giving way is the clean choice.

The price is stated by the status: for the 1.5 s to 2.7 s in which its brake-out would end
on the track, the agent flies `Valid` with `NoCleanStop`, where before it braked. In that
window an emergency stop (loss of coordination, expiry) would leave it standing on the
track with the vessel due there within `traffic_dwell` of its coming to rest, against
standing 1.25 m beside the track for certain. The culls honour the raised gap (it is set before any cull is applied), and the
choice is the same with culling on or off (tests `[crossing]`).

Within tiers 0 to 2 candidates are ordered by: not passing a body on the wrong side inside
the comfort gap; then cost; then index. Costs within 1e-9 relative are equal. The mark is
set in one place (check N, from the miss vector at closest approach), and for a long time no
test showed it being set: with that line disabled every test passed while the A01 crossing
and the A03 vertical encounter flew differently. Tests `[sides]` "evaluate: a pass on the
wrong side of a latched body is marked" and "select: a latched passing side is kept against
the cheaper way round" now fail without it.

    cost = w_dev |u − v_pref|²/c² + w_eff |acc − acc_pref|²/a² + w_chg |u − u_last|²/c²
         + w_comfort Σ_j 2 share_j max(0, m_j² − m0_j²) / (1 + t_j/2)

    m_j  = max(0, comfort_j − min(gap_j + 2 sweep tolerances, gap_j now)) / comfort_margin
    m0_j = max(0, comfort_j − gap_j now) / comfort_margin

with *u* the intent velocity, *c* = max(|**v_pref** − **w**|, 0.5 m/s) the speed the agent
is asked to fly now, and *acc_pref* the (attainable) acceleration of the preferred
candidate. Effort is measured from the preferred acceleration and not from zero: measured
from zero, coasting beats accelerating whenever the velocity error is under about 22 % of
*c*, and agents neither reach cruise nor brake for their slots in time.

Two things here differ from the frozen design, both because of what the flights showed
(the sequence of flights is in section 15).
*c* was the cruise speed. Against cruise, flying 1 m/s too fast 3 m from a berth costs
1/177 and any comfort term outbids it, so near a berth the arrival curve had no say in the
choice. Against the speed asked for, the same error costs what it is: a large part of the
manoeuvre. With cruise the last agent arrived at 87.6 s after 38.8 agent-seconds of
`Blocked`; with the speed asked for, at 69.0 s after 0.6.
The comfort term charged the whole missing gap, (comfort − gap)², of the closest approach.
The gap a pair has now is the same for every candidate, but it was charged undiscounted
(*t* = 0) to the candidates whose closest approach is now, those that open the gap, and
discounted to those that close further and later. In that 69 s flight agent 115, with 121
alongside 2.8 m away, was charged 0.51 for braking and 0.26 for coasting on; it flew
`repeat` and `coast` for eight seconds down its arrival curve, reached its berth's row at
7.7 m/s where the curve asked for 3.9, and overshot by 18 m. Only what a candidate loses
on the present gap is charged now (flown together with the tangent correction of section
4.6: last arrival 55.6 s, no `Waiting` or `Blocked` tick, smallest gap 3.1 m instead of
1.9 m). Comfort therefore keeps a gap from shrinking; it
does not push a pair apart, which is separation's job in the
preferred velocity. `share` is this agent's part of the
comfort gap: 1 against anything that cannot or will not dodge, otherwise proportional to
planning acceleration and `priority_ratio` per priority step, so a 0.5 m/s² agent takes 0.2
against a 2 m/s² one. Shares only weight comfort. They never enter a check. An agent at stage
3 of the stall ladder or above that has not given up (4.9), or on its way through a gap another agent made for it (4.9,
"Stand-off"), is charged no comfort against other *agents*: comfort is a wish, and among
agents that shut each other in it closes the last way out. Against obstacles and traffic it
is charged as always, and no check is touched, so the required gap stands (test `[select]`
"a squeezing agent keeps no comfort gap to agents, and still does to obstacles").

Within tiers 3 and 4 the order is: largest margin to the violated gap, then latest
violation, then lowest closing speed, then the smallest shortfall where the manoeuvre ends,
then index. The order issued is still an attainable acceleration within the cap: no
impulse, no invented braking.

**A gap that is already lost.** When the present gap is below what a check asks, every
candidate fails it at time 0, and the deepest point of every candidate that does not close
in further is the present gap. As first written the margin was compared as the sweep
reported it, and the sweep's lower bound lies under the truth by its refinement error on a
path that accelerates and is exact on one that stands still. So standing still was the
shallowest violation by a few millimetres, on every tick: an agent at rest 5 cm inside the
required gap of a hull, with its destination straight away from it, coasted in
`UnavoidableConflict` for ever, and so did two agents parked 2 m apart after
`min_surface_gap` was raised to 3 m. Two rules replace that (`note_failure`, `select.cpp`).
For a pair whose gap is lost as the paths begin, the margin is min(reported + 2 sweep
tolerances, gap now) − required, so candidates that go no deeper tie on it, with the
closing speed of the instant. And a new last key before the index, `end_gap`: what the
candidate's path still lacks of the required gap at the end of the checked interval (both
at rest, for check I), 0 if it ends clear. The candidate that ends further out wins until
one ends clear; among those the lower index wins, so the way out is no faster than it must
be. Flown (`tests/test_inside_gap.cpp`): 5 cm and 75 cm inside the gap of an obstacle, out
and `Valid` within 5 s and on to the destination; with the destination behind the
obstacle, out first (never deeper than the start) and then round; two agents 1.0 m apart
where 1.5 m is required, apart and `Valid` within 5 s; the tightened clearance, 3.5 m
apart within 20 s, also from two `Hold`s. No check is changed: these are tier 3 and 4
orders, reported with `host_assist` on every tick until the gap is open. Two bodies at
exactly one point are left as before (a coast): no direction separates them.

**Selection** for one agent:

1. List every other body once (`collect_bodies`), with culls that are provably
   result-neutral (below).
2. Generate candidates; evaluate `preferred` first to learn its limiters; add the tangent
   candidates.
3. Evaluate in ascending (base cost, index). Run I first, then F, then N; N only if I holds.
   Stop when the best so far is tier 0 on the right side and no remaining base cost is
   below its cost. In open space that is one or two candidates.
4. **Rest-velocity transition.** If the best failed check I or F (tier 1, 3 or 4) and the
   remembered rest velocity differs from the target's, repeat with the remembered one and keep the better
   result. A group that is retargeted or whose leader changes velocity thus keeps its old
   certified contingency (`Waiting`, `RestTransition`) until a brake-out to the new velocity
   is clear. A change of rest velocity alone never produces `UnavoidableConflict`.
5. Publish the winner's paths for the agents that decide later, and with them the rest
   velocity of the contingency just published (`AgentView::rest_velocity` is overwritten),
   so later agents sort this one into check I or F by the plan they actually see.

**Culls.** A body is skipped for a check only when no candidate could be affected. The
contingency of any ordinary candidate stays within

    D = a dt (dt/2 + T_hold + (s + a dt)/b) + s (dt + T_hold)

of the zero-acceleration contingency (*s* present speed relative to rest; braking straight
to rest is a contraction, so velocity differences do not grow while braking). If that
reference contingency certainly keeps more than `required + D`, the body is skipped for I and F.
At cruise *D* is about 2.0 m, so school neighbours at 12 m (3.9 m of slack) are skipped
while flying in step. The analogous bound on intent velocities skips bodies for N; it is
a bound on intents without their stop, so it covers a candidate for a body only when the
pair's anticipation ends before that candidate's intent begins to brake for its target,
and the body is looked at otherwise. The tests run selection with culling on and off and
require identical orders and Memory.

**Certainly clear, without a sweep** (`bounds.h`). Of a pair that is clear nothing is read but
that it is, and nearly every pair is. So every path is sampled once, at 11 common instants from
0 to 32 s, together with the integrals of |a| and |a|t up to each. Between any two instants *t0* and
*t1* a path is off the chord between its two samples by at most

    integral over [t0, t1] of (s - t0) (t1 - s) / (t1 - t0) |a(s)| ds

(the Green's function of the second derivative), which stays small however long the chord is once
the manoeuvre is over. If the chord of the relative motion keeps the gap asked for, both radii,
both errors and four sweep tolerances, `sweep()` would report the pair clear and is not called. The
culls above are the same test with *D*, or *U t* for the intents, added. It is one-sided: "not
certain" means that the pair is swept. No result depends on it. The tests compare it with the sweep
on random paths; a build with `FLIGHTWEAVE_VERIFY_BOUNDS` sweeps every pair it calls clear and
aborts if the sweep disagrees; `tests/state_hashes.cpp` holds the results of 35 flights as they
were before it existed. A body whose keep-out grows is always swept.

### 4.8 Passing sides (`sides.h`)

A side is a unit vector "pass with me displaced this way". It is a pure function of the
pair in (lower id, higher id) orientation, so both agents get exact mirror images in any
processing order: the present miss vector if there is one; else, within a group, the member
further out stays out, and when both sit in the same lane the outward pass goes to the one
not holding, then to the more able, then to the lower id; else the lower id's lateral axis;
else a hash of (seed, ids). It is latched (8 per agent; an eviction is counted in
`Result::side_evictions`) and changes only through the stall ladder. Sides rank candidates
of equal tier and can never override a check.

### 4.9 Progress and deadlock (`progress.h`)

Each agent remembers the least it has had left to fly. That is not the distance to its
target but the way there from where it can first be at rest relative to it: with **r** the
vector to the target, **w** its velocity relative to the target's and *b* the arrival
brake, *s* = |**w**|²/2*b* and

    path to go = s + |r − s · unit(w)|

which is the distance itself on a normal approach (straight at the target and able to stop
there), *d* + 2*s* flying straight away, 2*s* − *d* when it must overshoot, and never less
than the distance. The frozen design measured the bare distance, and that calls an agent
stalled for doing the right thing whenever its target is behind it: one sent back to the
group it came from at 10 m/s (A04) gets further away for 5.6 s while it brakes, one whose
frame steps its velocity falls behind before it catches up, and one that comes through its
finish too fast to stop (the A03 pair after the unavoidable conflict) passes within
centimetres of it and then cannot beat that record until it is back. All three climbed the
ladder to a sidestep, a flipped side and in the end `Blocked` with `host_assist` while
flying a clean turn (measured with the old measure and the same host: 13.0 s `Waiting` each
and 2.45 s and 1.30 s `Blocked` for the two agents of the A03 scene left to run; in A04
9.6 s `Waiting` for agent 203 and 8.0 s each for 204 to 206, 33.6 agent-seconds in all). Within
`progress_epsilon` of the target the record kept is still the path to go, for the same
reason. Without `progress_epsilon` of improvement
for: 2 s → `Waiting`; 4 s → a sidestep of 0.3 × cruise round whatever limits it, but no
faster than the agent is asked to fly at its aim, is added to the preference; 8 s → the passing or detour side is flipped, once, no sooner than 5 s after
a previous flip; 15 s → `Blocked`, `host_assist`, and the group reports `corridor_blocked`
or `needs_new_route`. A `Blocked` agent whose detour also reports the route blocked has
nothing left to try: its preference becomes its rest velocity, without the sidestep, and it
is braked to within a fiftieth of the coast deadband (1 mm/s) and then left to coast. Before
that the sidestep stayed in the preference for good, and an agent in front of a wall of
obstacles shuttled across its face (measured: 66.6 m flown for 0.47 m of net displacement
in the 68 s after the report, up to 2.3 m/s, an order with thrust on every tick; now 0.09 m
and 0.014 m/s after five seconds). Stage and detour are worked out afresh every tick, so it
flies on when the obstacle is moved or the host supplies a route (test `[progress]`
"blocked: ..."). A `Blocked` agent whose route is not blocked (one held up by other agents)
goes on trying for a while and then gives up ("Coming to rest among other agents", below). An
agent within `progress_epsilon` of its target is never stalled
(the last half metre of the arrival curve takes seconds); one that is holding, has no goal
or no valid target is not stalled either and forgets its record. The flip is retried
each tick until something can be flipped, once per stall; when the limiter is the detour
obstacle the detour normal and any latched side flip together. Pairwise deadlock was
expected not to occur (decisions are sequential and one party always sees the other's
choice). The first school flight had one, at the berths; its cause was intents that flew
on through their berths (sections 4.4 and 15), and with intents that stop the A01 flights
have no `Waiting` tick at all. Two stalled agents that shut each
other in come apart ("Stand-off", below); any other gridlock is detected and reported, not
solved.

**A target that is moved** starts a new record. Nothing tells the library that a
destination or a slot was given a new value, or a frame put somewhere else or given another
velocity: `Group::revision` need not change for it ("a target that merely moves does not
need a bump") and an agent without a group has none. As first written the record stood, so
an agent that had reached (100, 0, 0) and was sent on to (100, 400, 0) had "made no
progress" against a record of centimetres for the whole flight there: `Waiting` on 260
ticks and `Blocked` with `host_assist` on 367, in open space at cruise; a formation member
whose slot was put 300 m away, `Blocked` on 310. What is left to fly can only grow so fast
by flying: with **w** the relative velocity, *a* the largest relative acceleration (the
agent's limits plus the target's feedforward) and |d**w**| ≤ *a* d*t*, by at most

    |w| dt + a dt²/2 + (3 |w| |dw| + |dw|²) / b        (+ progress_epsilon)

in one tick (about 4 m at 12 m/s for the 2 m/s² drone at 20 Hz, 0.51 m at rest). When it has
grown by more than that since the last tick (`AgentMemory::last_remaining`), the target or the
way to it is not what it was, and the record is dropped exactly as on a new leg; the route
position and the leg length stay. What is left to fly includes the way round taken berths
(4.3, `AgentMemory::berth_extra`); a route that appears, ends or changes by more than the
bound starts the record afresh in the same way.
That test sees only a target that got further away. A berth handed over for one that is as
far or nearer went unseen, and it mattered once there was something else to forget than the
record: an agent that was backing out of a stand-off (below) when it was sent 150 m away
went on backing out for the rest of its ten seconds, away from its new berth, `Valid`
(crowded-88 shifted by 1 mm, agent 1027: 141.8 m still to go after 5 s and 146.7 m after 9 s;
a new `Group::revision` did not help, `begin_leg` left the stand-off standing). So the vector
from the agent to its target is remembered as well (`AgentMemory::last_to_target`): in one
tick it changes by −**w** d*t*, up to *a* d*t*², and if it is further than that and
`progress_epsilon` (0.5 m) from where it should be, at any speed and in any direction, the
target was moved: the record is dropped and the stand-off forgotten (`notice_moved_target`).
`begin_leg` forgets the stand-off too. The same agent now has 119.8 m to go after 5 s and
74.0 m after 9 s (tests `[retarget]`, `crowded.retarget_88_shifted`). A jump below half a
metre is not noticed, and is flown off
in less time than the ladder's first step. The same rule sees a body that is displaced
that far in one tick, which is as much a new situation. An agent that is really shut in
climbs the ladder as before (test `[retarget]`).

**On a route** the measure is taken against the waypoint of the run in progress
(`route_peek`), and reaching it starts a new record. As first written it was always taken
against the group's final target, so a run that does not lead toward that target was a
stall however well it was flown: one member sent out to (100, 0, 0), back to (−50, 0, 0)
and on to a frame at (200, 0, 0) was `Waiting` on 260 ticks and `Blocked` with
`host_assist` on 79, with `GroupReport::corridor_blocked`, while flying the route at
9.7 m/s. A waypoint is flown through, not stopped at, so the measure there carries no
stopping distance: it is *d* + *u*²/*b*, with *u* the speed that carries the agent away
from the waypoint (0 while it closes). With the stopping distance in it the agent would be
`Waiting` for the last seconds of every run: coming up to a waypoint at cruise, the path to
go stops falling one stopping distance out (59 m at 11.8 m/s). Flown with turns of 90, 120
and 180 degrees between two runs of 150 m and with the route above: no `Waiting` or
`Blocked` tick, and an agent whose run ends inside an obstacle still climbs the ladder
(tests `[route][flight]`).

The ladder acts on the limiter the last order named (`AgentMemory::limiter`). An agent that
has stalled usually stands still, and standing still comes close to nothing, so its own
manoeuvre names nobody. A stalled order therefore names what its *preferred* manoeuvre ran
into when its own names none (`orders.h`): the body of a failed check, or a neighbour inside
the comfort gap that makes moving on cost more than waiting. Without that the benchmark's
crowded scenes had `Waiting` and `Blocked` orders that named no limiter, and a ladder with
nothing to step round or flip against (section 15, triage). What the ladder cannot do is in
risk 21.

**Stand-off.** Two stalled agents can shut each other in: one stopped short of its berth
because another waits beside it, and that one cannot leave because of the first. Sidestep
and flip keep both where the trouble is. When an agent and the agent that limits it are both
at stage 3 or above in one rest frame, one of them backs out: straight away from the other at
the sidestep speed for twice `flip_cooldown` (10 s), until the two centres are three times both
radii apart (19.8 m for the school drone), where it waits for the rest of the time. The junior
(lower priority, then higher id) goes after 11.5 s without progress, half way between flip and
`Blocked`; the other after 15 s if that did not help. If just one of the two is as good as at
its berth (nearer than its own radius) the other is the junior whatever their rank, and that
one stays, unless the other is held up by a third agent and so will not move. (As first
written rank alone decided and nothing bounded the way: two schools of 42 side by side, agent
2020 lay 0.83 m from its berth, went 37 m away from it for agent 2009, whose berth was 27 m
off, and ended `Blocked` 3.98 m short. It now stays and arrives; 2009
is still shut out, 27.9 m short.) While it backs out its berth does not count as about to be taken
(4.3), and the agent it made room for may lay its route through that berth
(`berth_route_through_gap`). Once per stall and not twice running for the same agent, so an
agent that is shut in for good is not kept shuttling: it stays `Blocked` and asks. The rule
changes the preference only. `AgentMemory::stand_off_id` and `stand_off_tick` remember it
(since `memory_version` 5); it reads the stages of all agents after all are known, so processing
order does not matter (tests `[stand-off]`, `crowded.shuffled_88_shifted`). What it and the
squeeze of 4.7 bring is in risk 21.

**Coming to rest among other agents.** An agent that is held up by other agents went on
trying for good, and with the squeeze of 4.7 nothing kept it in one place while it did. Agent
1091 of crowded-240 lay a metre and a half from its berth, `Blocked`, and was flown to and fro
beside it: thrust on 1665 of the last 1800 physics ticks, 57 reversals and 25 m flown in 30 s,
until it slipped in at 547 s in a run made long enough. In a school of 60 whose berths, at 10 m
pitch, are dealt out at random, one agent did that for 184 s. Two causes, two rules:

- The sidestep was a share of cruise, up to 4 m/s, wherever the agent was. A metre from the
  berth the arrival curve asks for well under 1 m/s, so the preference pointed past the berth
  and turned with every change of the limiter. The sidestep is now never faster than the speed
  asked for toward the aim. Far out nothing changes.
- After `blocked_after` + 3 `flip_cooldown` without progress (30 s) everything has been tried:
  the last stand-off begins at `blocked_after` and lasts two cooldowns, and the third is there
  to use the room it made. The agent has then *given up* (`has_given_up`): no sidestep, and it
  keeps its comfort distance again. What is left of its preference is the way to its berth. So
  it comes to rest in front of what blocks it, and flies on when that has gone. A stand-off it
  has not had in this stall it still makes, once.

Time spent faster than 0.1 m/s under a `Blocked` order, before and now: 1485 and 57
agent-seconds in six flights of that school (300 s each; the most by one agent 184 s and 27 s),
387 and 88 in eight flights of the two schools side by side; and more agents arrive, 21 and 4
stranded in the first and 11 and 9 in the second. Tests: `test_packed_flight.cpp` (six flights
of 20 and 24 agents, 408 and 8 agent-seconds) and `crowded.honest_*`, which ask of every
stranded agent that it has stopped.

A `Waiting` order says what it waits for with the same precedence as a `Blocked` one: a
goal inside a keep-out (`GoalInsideKeepOut`) or a route that cannot be flown
(`RouteBlocked`) is the reason from the first stalled second, then `SideFlipped`, then
`Stalled`. Before, those two causes were named only once the agent was `Blocked`, 15 s in.

### 4.10 Arrival and holding (`arrival.h`)

Velocity orders are used all the way in: the arrival curve gives 0.36 m/s at 0.5 m and
0.1 m/s at 0.13 m. Inside the group's arrival tolerances (0.5 m, 0.1 m/s) the `hold`
candidate is offered: the agent is then certified as a ball of radius *r* + 0.75 m riding
its slot, and gets a `Hold` order naming its target point, offset, group and anchor. Two
holding school drones need 6.6 + 1.5 + 2 × 0.75 = 9.6 m between slots; the grid has 12 m.
A holding agent takes no share of anyone's avoidance and ignores the intents of the
cooperating agents that go round it, so late arrivals go round it; it still leaves its
station for traffic. "Go round it" means the agents with its own rest velocity and any
agent that is not on station itself. An agent that keeps station in a group with another
rest velocity is carried along by its frame and goes round nobody: to a holding agent it
is traffic, and check N applies. (As first written the exemption covered every guided
agent, and an agent parked on a fixed berth and one on station on a frame moving at 3 m/s
flew through each other, both `Hold` and `Valid`; test `[select][hold][flight]`.) `arrived`
latches after `hold_time` (2 s) inside the tolerances, stays while the agent is inside or
still holding, and drops when it is neither; the group is `ready` when every guided member
has arrived. A remembered Hold plan counts as a ball on its slot only while the agent is
still holding on a target that resolves; after a new leg or a lost target it is flown out
from the realised state with the allowance kept in its radius.

The point of an order (`target_position`, `target_velocity`) is the point **as it is when
the order takes hold**: the target of the snapshot advanced by the agent's latency ticks,
position + velocity · *L*dt + acceleration · (*L*dt)² / 2. The timeline counts from receipt
and `reference()` advances the point from there, as it does for every other kind, whose
`velocity` already allows for the orders in flight. As first written the point was that of
the snapshot instant, and a pilot with latency that followed `reference()` kept station
frame speed × latency behind its slot while the library certified it as riding the slot:
0.4 m at 2 m/s with 0.2 s, and at 8 m/s with 0.1 s the hold broke at its allowance and was
re-acquired for ever (worst 0.76 m, 186 of 800 orders not a `Hold`). Now the error is below
1 mm at 2 and 8 m/s with 1, 2 and 4 latency ticks and on a frame accelerating at 0.1 m/s²
(tests `[latency][hold]`). Without latency nothing changes. A frame that changes its
acceleration inside the latency is not predicted; that is left to the hold allowance.

### 4.11 Execution feedback (`planning_limits.h`)

On `PilotStatus::Saturated`, on an achieved acceleration below 60 % of what was ordered, or
on a realised position more than half the tracking tolerance from the planned one (the
last two are not judged for a Hold plan, whose pilot is allowed the wider hold allowance;
the position test never fires on 1e-6 m or less, so a tolerance of 0 does not derate a pilot
that tracks exactly on its rounding),
the remembered authority scale is multiplied by 0.8 (floor 0.25) and the agent reports
`LimitedAuthority`.

A pilot is not judged for the response time its Ability declares. The acceleration that
acted during a period belongs to a *run* while it stays within 0.1 · (1 − `achieved_fraction`)
of the planning acceleration of the order the run began with (Memory: `settled_order`,
`settled_tick`); a larger change starts a new run. The achieved acceleration of a period is
compared with its order only if the run began at least `response_time` before the period
did. The band is small enough that a pilot which has reached any order of the run passes
the 60 % test against the present one. With `response_time` zero every period is judged, as
before. After 1 s without such a tick it recovers by 2 % per tick. The scale
multiplies speed, acceleration and braking limits, so the agent asks for less, brakes
earlier and flies slower (through the leg cap).

**The plan in Memory is limited with it** (`limit_plan_brake`). A plan was certified with
the brake the body had when it was made. When the planning brake of this tick is smaller
(the host lowered `Ability::authority`, the agent was derated, the pilot reported a longer
stopping distance), the plan's `fallback_brake` is lowered to it before anything reads the
plan: the remainder that every other agent plans against, the keep candidate, and the
order that keep issues then all brake as the body is believed to. It is never raised. As
first integrated all three took the remembered brake: after a drop of authority from 1.0
to 0.3 on the approach to a berth 3 m in front of an obstacle, 231 orders in the 11.5 s
that followed carried `fallback_brake` 1.7 m/s² for a body that brakes at 0.6 at most, with
`acceleration_cap` raised to 1.7 to fit; the agent was certified `Valid` on a stop the body
could not make (148 orders with a negative `closest_gap` and another status), and
`UnavoidableConflict` came 7.4 s after the drop, 0.9 s before the gap was gone. It now
comes on the tick that sees the drop, 7.3 s before the gap is lost, with `host_assist`;
no order carries a brake or a cap above `max_braking` × `authority` (tests `[authority]`).
The library cannot make the stop: nothing can at 0.6 m/s² from there. What the flight
then does is in risk 23.

### 4.12 Giving way (`giveway.h`)

Selection looks ahead for as long as it takes to stop: check N over a reaction time plus the
time to brake the closing speed, check F until `traffic_dwell` after rest. For an agent
that stands still in its frame that is 4 s, whatever is coming, and getting out of the way
of a 30 m vessel from rest takes 17 s. Worse, every intent of an agent near its station
ends on that station (`IntentStop`), so no candidate means to leave it. As first
integrated, a member on station with an obstacle on its frame's track, or a drone on a
berth with a vessel coming straight at it, held until 4.4 s before contact, then reported
`UnavoidableConflict` for something that had been in every snapshot for half a minute, and
was hit when the body was large or the agent weak (measured below).

The station is therefore given up early, where the goal is made. For every guided agent
with a goal, each body that moves relative to its station and will not go round it is
looked at: a contact that moves in the station's frame; an uncontrolled agent that does; a
guided agent that keeps station (Memory: `holding`) in a group with another rest velocity,
if this agent yields to it (the higher `priority` keeps its station, at equal priority the
higher id); its track is its station's. An agent with the same rest velocity is never such
a body, whatever its velocity at the instant: the first version took any holder that moved
at more than `static_speed_tolerance`, and a neighbour that was settling on its berth sent
agents off theirs (97 agent-ticks of `Waiting` / `AvoidAgent` and a last arrival 3.7 s
later in the heavy-body diagnostic flight of section 15, which is how it was found). With **p**, **u** the body's position and velocity relative to the station, it
is within

    ρ = body radius (grown to closest approach; a holding agent's allowance included)
        + agent radius + required gap
        + max(comfort_margin + closing_time_margin |u|, 10 sweep tolerances)

of the station from *t_in* to *t_out*. The station is given up when *t_out* > 0, *t_in* is
inside `max_horizon`, the agent could be on station before the body has left (straight
distance at the speed cap ≤ *t_out* + `traffic_dwell`), and it is time to go:

    t_in ≤ anticipation_min + traffic_dwell + 1.5 T        (+ 2 s once it is not holding)

with *T* the time to fly the displacement *d* from rest and stop there (planning
acceleration up to the cruise a leg of *d* allows, then the arrival brake). The weaker
agent and the larger body start earlier. The body that reaches the station first decides.
The agent's target becomes the **stand-off**: the nearest point at ρ from the body's track
line, on the side the agent is already on if it is further out than the station, else on
the station's side, else (station on the line) along the agent's lateral axis. It moves
with the station.

Everything downstream sees the stand-off as the target: the preference flies the arrival
curve to it, intents stop there, the leg, and with it the cruise cap, is the way to it (an
agent that has sat on its slot since its first tick has a leg of centimetres, and its
avoidance was capped at 0.28 m/s). It is not a station: no `Hold` is offered there, the
agent is not `arrived` and the group not `ready`, and the stall ladder does not run. The
order says `Waiting` with the reason for the body (`AvoidTraffic`, `AvoidObstacle`,
`AvoidAgent`, `YieldPriority`), phase `Yield`, and `target_position` is the stand-off.
When the body has gone by, the target is the station again. Nothing is kept in Memory: the
answer is a function of the snapshot, decided for every agent before any is applied.

This is a preference, like the detour. Every candidate is still checked against every
body, and nothing here enters a check or the claim of section 5.

Measured (tests `[giveway][flight]`, reference pilot, 60 Hz, swept): a member on station
0.3 m off the line of a 30 m obstacle, frame at 10 m/s, used to keep `Hold` until 32.45 s,
report `UnavoidableConflict` at 32.60 s and, flown by the pilot of
`examples/01_minimal.cpp`, pass through the obstacle (−4.94 m; the reference host's pilot
got round with 1.88 m after 82 ticks of `UnavoidableConflict`). It now leaves at 11.45 s,
25 s before the obstacle reaches its station's keep-out, passes with 4.25 m under either
pilot, and holds again at 58.5 s; no conflict is reported. The same for radii of 15 m to
40 m, at 13 m/s, and with the body given as `Traffic`. On a fixed berth with a 1 m body
coming at 3 m/s from 90 m: a 2 m/s² drone leaves at 13.35 s and a 0.2 m/s² one at once
(both first moved at 24.8 s before, the strong one with 20 ticks of `UnavoidableConflict`
and `host_assist`, the weak one losing the gap at 0.25 m); both now keep 3.5 m. An agent
parked on a berth and one on station on a frame at 3 m/s (section 4.10): the lower id
leaves at 12.75 s and they pass at 4.5 m, where the first fix alone left 2.8 m, a second
of `UnavoidableConflict` and `Valid` orders that predicted a penetration.

What it does not do is in risk 22.

---

## 5. Safety: what is claimed, and on what assumptions

**Claim.** At every committed tick, the contingencies of all guided agents with a common
rest velocity keep the required gap from each other and from every obstacle at rest in that
frame, for all time. Therefore if coordination stops at any moment, those agents come to
rest (at their rest velocity) without losing clearance to each other or to those obstacles.

**Argument.** Induction over ticks and over the decision order. An agent may only commit a
contingency that clears the published contingency of every other such agent: the new one of
those that decided before it, the remaining old one of those after it. Its own `keep`
candidate is the remainder of a contingency that cleared all of them one tick ago, and
they have either kept theirs or replaced it with one that clears it. So `keep` passes
check I, a tier 0 to 3 choice always exists, and the property carries over.

**Assumptions.** Each is necessary; the tests must exercise their failure.

1. Every cooperating agent of the region is in the same snapshot and the same `step()`.
2. Pilots follow the reference motion within `tracking_tolerance` (0.25 m), never exceed
   `acceleration_cap`, and execute the expiry branch when an order runs out.
3. `Ability` is truthful and conservative, latency included.
4. Obstacles keep their stated velocity; proxies cover the hulls; a body with a compound
   proxy keeps the attitude of the snapshot over a prediction (one that is reported as
   spinning is taken as its bounding sphere).
5. The state at a fresh start is separable (brake-outs from the initial state are clear).
6. The rest velocity changes slowly compared with a brake-out. For rotating frames,
   ω² · |slot offset| must be small against the planning acceleration.

**Not claimed.**

- Against traffic, uncontrolled agents and agents of a group with another rest velocity
  there is prediction (checks F and N) but no invariant. A non-yielding mover that turns
  outside its declared uncertainty can cause a conflict; it is reported.
- A fresh Memory, a newly appeared agent, or tracking error beyond the tolerance can start
  an agent in tier 4. It is reported on the first decision, with a bounded order.
- Liveness in dense multi-agent gridlock. It is detected and reported.

**Evidence required.** The safety statement for A01 to A04 is the swept clearance of the
*realised* 60 Hz trajectories, including the final hold, computed by a checker in the
reference host (`host/src/clearance.cpp`) that shares no code with `sweep.cpp`. Any tier 3 or 4 tick in A01 or A02 is a defect to
investigate, not a tolerated event: it means an assumption was broken.

---

## 6. Determinism, Memory and capacity

- **Order independence.** Inputs are indexed by ascending id before any arithmetic. Every
  loop and floating-point sum runs in id order or in decision order. Pair quantities (sides)
  are computed in (lower, higher) orientation and mirrored by exact negation. Shuffled input
  arrays give bit-identical orders and Memory.
- **No hidden state.** No wall clock, addresses, unordered containers, statics or global
  random state. "Randomness" is splitmix64 of (seed, ids, channel), recomputed, never
  stored.
- **Replay.** Same build, same inputs, same Memory: identical orders and Memory, bit for
  bit. Across compilers and CPUs: agreement to tolerance only (documented per test).
  `hash(Memory)` and `hash(span<Guidance>)` are the canonical state and command hashes.
  The hasher is FNV-1a fed each 64-bit word as eight bytes, least significant first (a
  whole-word xor would let two sign flips cancel); the order hash digests each order and
  sums the mixed digests, so it does not depend on the span's order.
- **Render rate.** The library sees coordination ticks only. A host with a fixed-step
  accumulator produces the same tick sequence at 24, 60 and 144 Hz; the example runner must
  implement one.
- **Origin shift.** Only differences of input positions are used, so a shifted run differs
  by rounding (about 1e-11 m at 1e5 m). A discrete choice sitting exactly on a tie can
  amplify that; the tolerance is 1e-6 m on relative paths for shifts up to 1e5 m
  (`a05_shift_tolerance` in `host/cases.h`). Measured on the A01 baseline with the origin
  moved by (1e5, −2e5, 3e4) m: 2.5e-8 m at most when the whole run is flown in the moved
  frame, 2.8e-8 m when the origin is moved at 12 s with `rebase()`, over 3,294 ticks and 30
  agents. No discrete choice flipped in either; nothing guarantees that for another scene,
  and the test compares the paths, it does not assume them.
- **Memory.** A plain value: `Memory{}` is reset; copying is save and restore; `operator==`
  compares the header and the entries in use. `version` must match. It caches three kinds
  of frame-dependent data (planned position; rest, planned and intent velocities), which
  `rebase()` transforms together. Sizes at default capacity: 367,672 bytes, of which 106,496 are
  release B's `docks` (416 each, unused by a host without sockets); before `memory_version` 7
  261,168 bytes (1,016 per agent;
  257,072 and 1,000 before the stand-off of section 4.9; `last_to_target` of version 6 fits in
  what was padding;
  246,832 and 960 before the fields of section 4.11 were added).
- **Membership** is the difference between the snapshot and Memory at the tick boundary.
  There is no event API to get out of step with. Join and leave in one tick is a `Moved`
  event resolved in id order; unaffected agents' memory is untouched byte for byte.
- **Capacity.** `workspace_bytes(Limits)` = 4096 + 3072·agents + 768·groups + 384·contacts
  + 64·proxy spheres (856 kB at 256 / 32 / 64 / 256; 98 kB for the school). All of these
  are counts the host controls. The block is carved once, at `bind()`, with the reports
  first and every array at a fixed place, so a later rejected step cannot disturb the
  reports of the last committed one. Nothing is ever dropped: no neighbour cap, no constraint
  cap, no pair pool. The one bounded table is the passing-side memory, a preference whose
  evictions are counted.
- **Allocation.** None, anywhere in the core. No exceptions, no RTTI.

---

## 7. Default parameters

Ranges are in the headers and enforced by `validate()`.

| `Config::safety` | Default | | `Config::selection` | Default |
|---|---|---|---|---|
| `min_surface_gap` | 1.0 m | | `comfort_margin` | 2.0 m |
| `tracking_tolerance` | 0.25 m | | `closing_time_margin` | 0.1 s |
| `speed_fraction` | 0.95 | | `anticipation_min` / `_max` | 4 s / 30 s |
| `acceleration_fraction` | 0.90 | | `anticipation_brake_fraction` | 0.7 |
| `contingency_brake_fraction` | 0.85 | | `intent_time` | 1.0 s |
| `arrival_brake_fraction` | 0.60 | | `nudge_fraction` | 0.5 |
| `order_grace_ticks` | 1 | | `priority_ratio` | 4 |
| `max_snapshot_age` | 0.25 s | | weights dev / effort / change / comfort | 1 / 0.05 / 0.3 / 4 |
| `max_horizon` | 40 s | | `coast_deadband` | 0.05 m/s |
| `traffic_dwell` | 4 s | | `side_min_miss` | 0.05 m |
| `uncontrolled_uncertainty` | 0.25 m/s | | `side_release_time` | 1.0 s |
| `hold_allowance_factor` | 1.5 | | | |
| `sweep_tolerance` | 0.005 m | | | |

| `Config::routing` | Default | | `Config::progress` | Default | | `Config::authority` | Default |
|---|---|---|---|---|---|---|---|
| `lookahead_time` | 20 s | | `progress_epsilon` | 0.5 m | | `derate` | 0.8 |
| `detour_margin` | 3.0 m | | `waiting_after` | 2 s | | `floor` | 0.25 |
| `detour_release` | 0.5 m | | `sidestep_after` | 4 s | | `achieved_fraction` | 0.6 |
| `max_detour_passes` | 3 | | `flip_after` | 8 s | | `recovery_delay` | 1 s |
| `brake_leg_fraction` | 0.2 | | `blocked_after` | 15 s | | `recovery_rate` | 1.02 |
| `static_speed_tolerance` | 0.05 m/s | | `flip_cooldown` | 5 s | | | |
| `max_target_age` | 0.5 s | | `sidestep_fraction` | 0.3 | | | |

| `Style` | `loose()` | `precise()` | Unit, range |
|---|---|---|---|
| `spacing` | 12 | 12 | m, [1e-3, 1e4] |
| `neighbor_range` | 30 | 20 | m, [spacing, 1e5] |
| `cohesion` | 0.1 | 0 | [0, 1] |
| `alignment` | 0.4 | 0.2 | [0, 1] |
| `separation` | 0.5 | 0.2 | [0, 1] |
| `stiffness` | 0.8 | 2.0 | 1/s, [0.2, 4] |
| `rigidity` | 0.3 | 1.0 | [0, 1] |
| `cruise_speed` | ∞ | ∞ | m/s |
| `response_time` | 1.0 | 0.5 | s, [0.1, 10] |
| `variation` | 0.5 | 0.1 | [0, 1] |
| `berth_inner` / `berth_outer` | 15 / 60 | 5 / 20 | m |

`ArrivalPolicy`: position 0.5 m, speed 0.10 m/s, hold 2.0 s. These are inside the
acceptance thresholds (1 m, 0.15 m/s) on purpose.

`cohesion` of `loose()` was 0.3 in the frozen design. Cohesion pulls a member toward the
centroid of its neighbours at up to cohesion · 0.25 · cruise · (1 − rigidity): 0.70 m/s at
0.3. Separation answers with 0.5 · 0.25 · cruise · (1 − rigidity) · (1 − d/spacing) per
neighbour, which only balances that pull at d = 0.4 · spacing = 4.8 m, inside the bodies.
So the school closed up along its length (front rows 12.5 m/s, rear rows 13.2 m/s) until
the selection held it apart, and a follower closing at 0.65 m/s on a leader sits on the
edge of check I already at 13 m. Measured in the baseline flight with 0.3: agents were
"avoiding an agent" on 9,233 of 33,390 agent-ticks, changed candidate 997 times between
9 s and 35 s, and agent 107 spent 30 s to 35 s in one-tick bursts of full acceleration
behind 119. With 0.1 the pull is 0.23 m/s at most, for which the comfort gap engages
before check I does: 4,140 agent-ticks, 436 candidate changes, the bursts gone (2 isolated
ones in the whole flight against 14), and the school keeps its length (48.7 m at 10 s,
51.9 m at 36 s). The balance point of the flock terms alone is still inside the comfort
distance (risk 18).

---

## 8. Order kinds and jetselect

The core does not link jetselect. The mapping below is built in `examples/jetselect/`
(`fwjet::JetSelectPilot`, behind the reference host's `Pilot` seam) and measured there; the
A01 flights through it are in section 15. A pilot calls `reference(order, dt, seconds)`
every physics tick, at the start and at the end of the tick, and feeds jetselect from it.
Attitude is the host's: the pilot gives the attitude the body had on its first tick as an
explicit `Attitude::orientation` goal on every step (largest excursion in the A01 flights:
1.0e-16 degrees).

| flightweave | jetselect command each physics tick | Notes |
|---|---|---|
| `None` | no `step` on the library's behalf | body is parked, locked or flown by someone else; it drifts |
| no order yet, `Coast` | `Translation::free()` | inertia preserved; the attitude goal is still given |
| `Velocity` | `Translation::match({.target = {.velocity = s, .acceleration = (s' - s) / h}, .control_point = order.control_point})`, `s` the velocity setpoint now and `s'` at the end of the tick | for this drone under a 1.8 m/s² order: 1.800000 m/s² peak, 5.5e-15 m/s from the setpoint, 2.3e-13 m from the reference motion |
| `Stop`, any expired order | the same `match`, on the expiry branch of `reference()` | never a `go_to` to the present position |
| `Hold` | the same `match`; the setpoint is steered by a station-keeping loop toward `r.position` (critically damped, 2 rad/s, closing at no more than half the order's `velocity_tolerance`), limited like every setpoint | the pilot closes the position loop at 60 Hz against same-instant target data |
| `Approach` (B) | `go_to` with moving target, `control_point`, `max_speed`, plus `Attitude::orientation` | reserved; not issued in A |

**The setpoint.** jetselect goals carry no acceleration limit: its velocity loop takes an
error e out at 9 e per second at 60 Hz (measured: a h / e = 0.15), up to everything the
thrusters have, which for this drone on its sixteen trim jets is 7.51 m/s² along x, 9.24
to 13.11 m/s² along y and 10.43 to 12.62 m/s² along z. So the limit lives in what the pilot
asks for. The setpoint `s` starts at the realised velocity when an order is received and
moves toward the reference by at most `limit * h` per tick, `limit` being the smaller of
`Guidance::acceleration_cap` and what `Ability` allows in that direction; its speed
relative to the order's rest velocity stays within `Ability::max_speed`. jetselect is asked
to have velocity `s` now and to change it by exactly the setpoint's change over the tick. A
body on its setpoint therefore gets force = mass x that change and nothing from jetselect's
velocity loop. For a `Velocity` order the reference already obeys the cap, the setpoint is
the reference, and the limiter does not act (0 ticks in A01); when it does act the tick is
reported as saturated.

Why not the obvious mappings, measured on this drone: a `velocity` goal stepped to 14 m/s
peaks at 7.5 to 13.1 m/s² (whatever the axis has); a `velocity` setpoint on a 1.8 m/s² ramp
without the feedforward lags 0.17 m/s; the same setpoint stepped at 20 Hz peaks at
2.10 m/s² in a physics tick, above the scene's 2; and `go_to` plans its braking at 0.8 of
real thruster authority (about 7.4 m/s² here; quoted, not repeated). Because the setpoint
is re-based on the realised velocity at every order, error does not accumulate over a
flight, and a wrong mass shows as a different achieved acceleration rather than as a
growing tracking error (section 15).

**Feedback.** The reference host builds `Agent::feedback` from what the pilot reports, as
for any pilot: the achieved acceleration is the realised change of velocity over the
coordination period, and `PilotStatus::Saturated` is set when the pilot reported saturation
in it. The JetSelect pilot reports saturation when its limiter cut the demand or when the
jets did not deliver the feedforward. For the second it compares the force that came back
with the force it asked for, in jetselect's own model of the body, whenever a jet is at its
cap. jetselect's own report does not suffice and this was found by test: it cuts its request
back to what the layout can do before allocating, so `force_fraction` stays 1, and it
reports `Status::Saturated` for a `match` only once the velocity error has grown, which
after a re-base takes more than one tick. Both are still counted. `estimate_stop()` is not
called: `Feedback::has_stopping_distance` stays false and the library plans its braking from
`Ability::max_braking`, which this drone exceeds on every axis.

`step` for jetselect runs at the physics rate, once per body per tick, with one
`jetselect::Memory` per body (stepped at 20 Hz, a velocity step that settles in 1.5 to
2.2 s takes 2.65 to 3.3 s; the 20 Hz figure is quoted, not repeated). The drone's centre of
mass is 0.12 m from its body origin. flightweave positions are body origins: the pilot
passes `control_point` (zero in free flight) so that jetselect steers that point, and the
example's integrator converts between origin and centre of mass (`rigid_body.h`). The
returned nozzle forces are summed into one force and one torque about the centre of mass
and integrated once per tick with a fourth-order Runge-Kutta step (quaternion and Euler's
equations included), which at a held attitude is exact constant acceleration. No velocity
is written anywhere.

---

## 9. Numeric analysis of school.json

The analysis made before any flight, with what the A01 flights of section 15 measured set
against it (**Measured:** lines; reference host, 60 Hz physics, 20 Hz coordination). 30
agents on a 3 × 5 × 2 grid at 12 m; radius 3.3 m; 14 m/s; 2 m/s²; obstacle radius 42 m at
(0, 250, 0); travel 500 m along +Y.

**Separations.**

| Pair | Required centre distance | Available |
|---|---|---|
| two moving drones | 3.3 + 3.3 + 1 + 0.5 = 8.1 m | 12 m grid: 3.9 m slack |
| moving and holding | 8.1 + 0.75 = 8.85 m | 12 m |
| two holding | 8.1 + 1.5 = 9.6 m | 12 m |
| drone and obstacle | 42 + 3.3 + 1 + 0.25 = 46.55 m | detour radius 49.55 to 49.9 m |
| drone and intruder | 8 + 3.3 + 1 + 0.25 = 12.55 m, growing | |

**Motion budget.** Cruise 13.3 m/s. Acceleration at 1.8 m/s²: 7.4 s, 49 m. Contingency
stop at 1.7 m/s²: 52 m, 7.8 s (53.4 m with commit and grace). Arrival curve at 1.2 m/s²
with T = 1.25 s: starts 90 m out and takes 17.1 s to reach 0.1 m/s at 0.13 m.
**Measured:** peak speed 13.300 m/s, peak acceleration 1.800 m/s²; every agent is last at
12.5 m/s or more between 36.0 s and 36.9 s, 76 m to 83 m from its berth, and from there its
speed never rises again: below 0.15 m/s from 51.8 s to 52.9 s, arrived (2 s inside the
tolerances) at 53.8 s to 54.9 s.

**Detour.** Every straight line is blocked, and the obstacle is within the 266 m look-ahead
for the front four rows at once (the back row after about 8 m), so agents accelerate from
rest already on their tangent heading, 7.6° to 11.1° off +Y. No turn is needed going in.
Each agent picks the side its own lane lies on, so the six lanes become six files at
azimuths ±90° (x = 0 lanes) and ±26.6°, ±153.4° (corner lanes) on a ring of about 50 m:
a cross-section that opens from 24 × 12 m to about 90 × 100 m and closes again. Adjacent
files are 45 to 53 m apart at the ring. Rows follow in trail at 12 m.

Hugging the ring at 13.3 m/s would need 3.6 m/s², which is not attainable; agents overshoot
outward (the safe side), then turn 17° to 20° back toward their berths on a radius of at
least 98 m. Predicted surface gap at the obstacle: 4 m or more against 1 m required.
**Measured:** headings 7.9° to 11.2° off +Y at 10 s; at y = 250 the school spans x from
−46.8 m to 46.6 m and z from −50.4 m to 50.4 m on a ring of 49.9 m to 50.5 m (six files);
smallest swept gap to the obstacle 4.27 m (agent 112).

**In trail.** If a leader brakes at once and its follower only after its commit and grace
(0.1 s), the follower closes by 13.3 × 0.1 = 1.3 m; the slack is 3.9 m.
**Measured:** smallest swept gap between two agents 3.18 m (106 and 112, at 23.7 s, at
the ring), against 1 m required and 1.5 m planned; the school is 48.7 m long at 10 s and
51.9 m at 36 s.

**Time.** Path 505 to 508 m. 7.4 s acceleration + about 27.7 s cruise + 17.1 s arrival
curve + 2 s hold = **about 54 s** per agent against 90 s. Speed never plans above 13.3 m/s
and acceleration never above 1.8 m/s² (expiry braking 1.7), against checks at 14 and 2.
**Measured:** paths 505.6 m to 509.0 m; all 30 arrive between 53.77 s and 54.90 s, with
and without the intruder.

**Intruder** (radius 8 m, appears at t = 22 s at (−80, 370, 0), 10 m/s along +X; it reaches
x = 0 at 30 s). Rows reach y = 370 between about 30 s and 34 s. Sweeping it through the
modelled baseline paths (tangent, arc at 49.55 m, tangent, at the speed profile above):

| Files | Closest centre distance | When |
|---|---|---|
| +x (ids 105, 106, 111, 112, 117, 118: the three rear rows) | 14.1 to 16.4 m | 32.3 to 33.4 s, near (28, 370, ±14) |
| +x, two front rows | 21 to 27 m | 31 to 32 s |
| x = 0 and −x | 30 m or more | |

The required centre distance is 12.55 m (plus whatever velocity uncertainty the host gives
the contact) and the comfort distance about 2.5 m more. So six agents of one side should
deviate, mildly, and the rest should not react. That is the local response the brief asks
for, but 14.1 m against 12.55 m is far too close to call from a model that ignores the
overshoot at the ring. **The runner must sweep the intruder through the realised baseline
paths and, as the acceptance text requires when the encounter is too easy, add the
documented second run with the crossing time shifted to intercept; plan for that run from
the start.** The intruder is supplied as a `Traffic` contact only from tick 440; guidance
never sees future data.

**Measured.** The model was too kind. Swept through the realised baseline paths on its
nominal schedule the intruder comes to a surface gap of −0.75 m from agent 106 at 33.6 s
(centre distance 10.55 m): it would have hit, so the nominal crossing run exercises
avoidance and `--shift auto` adds no second run. How close this is to a miss is shown by
the flight before the cohesion default changed (section 15), whose baseline the intruder
cleared by 1.12 m; there the shifted run (−0.77 s) was made and passed with 4.88 m. In the
crossing run the smallest swept gap to the intruder is 4.72 m (agent 111, 33.1 s). Against
the baseline flight, tick for tick:

| Agents | Closest centre distance to the intruder | Largest displacement from the baseline |
|---|---|---|
| 106, 111, 112, 118 | 16.0 m to 17.3 m | 1.0 m to 6.9 m |
| 105, 117, 123, 124, 130 (+x files) | 18.2 m to 23.7 m | 0.12 m to 0.29 m |
| 104, 110 (neighbours, at their berths' approach) | 40.6 m, 45.8 m | 0.19 m, 0.11 m |
| the other 19 | 25.4 m and more | under 0.05 m |

The first displacement above 5 cm is at 24.3 s (agent 106), 2.3 s after the intruder
appears. Arrival times change by 0.23 s at most (agent 106).

**Other schedules.** The intruder shifted by −3 s to +6 s, each run under the acceptance
assertions (`flightweave_school --shift`). Earlier and slightly later schedules never
showed a defect; from +2.5 s on they did, and it is fixed (section 4.7, "the stop that is
the closer call"). Agent 106 is the last of its file to cross the intruder's track. With
the intruder 2.5 s or more late it is still short of that file when 106 comes up to the
track: flying on is predicted clear by a wide margin (check N passes), but for about two
seconds of the approach a brake-out would come to rest on the track less than
`traffic_dwell` before the intruder sweeps it, so every candidate but `brake` failed
check F (26 or 27 of them, tick after tick), tier 0 was preferred to tier 1, and 106 braked
to the edge of the track and let the intruder by.

| Shift | Before: intruder gap (agent) | 106 lowest speed, 25 s to 36 s | last arrival | After: intruder gap (agent) | 106 to the intruder | 106 lowest speed | last arrival | 106 ticks `NoCleanStop` |
|---|---|---|---|---|---|---|---|---|
| −3 s | 5.437 m (129) | 12.52 m/s | 54.883 s | 5.437 m (129) | 18.3 m | 12.52 m/s | 54.883 s | 0 |
| −2 s | 5.185 m (124) | 12.46 | 54.883 | 5.185 m (124) | 13.6 m | 12.46 | 54.883 | 0 |
| −1 s | 4.916 m (111) | 12.62 | 54.883 | 4.916 m (111) | 5.27 m | 12.62 | 54.883 | 0 |
| −0.5 s | 4.780 m (106) | 12.47 | 54.883 | 4.780 m (106) | 4.78 m | 12.47 | 54.883 | 0 |
| 0 (A01) | 4.773 m (111) | 12.58 | 54.883 | 4.773 m (111) | 4.90 m | 12.58 | 54.883 | 0 |
| +0.35 s | 4.449 m (106) | 12.52 | 54.883 | 4.449 m (106) | 4.45 m | 12.52 | 54.883 | 0 |
| +0.7 s | 4.786 m (111) | 12.36 | 54.883 | 4.786 m (111) | 4.99 m | 12.36 | 54.883 | 0 |
| +1.5 s | 4.685 m (105) | 12.48 | 54.883 | 4.685 m (105) | 4.91 m | 12.48 | 54.883 | 0 |
| +2.5 s | **1.374 m** (106) | **3.05** | **58.917** | 4.963 m (105) | 5.18 m | 12.42 | 54.883 | 42 |
| +3.2 s | **1.431 m** (106) | **2.67** | **59.650** | 6.121 m (126) | 7.54 m | 12.47 | 54.883 | 46 |
| +4 s | **1.252 m** (106) | **1.86** | **61.500** | 4.768 m (125) | 13.0 m | 12.52 | 54.883 | 35 |
| +5 s | **1.946 m** (106) | **1.86** | **62.600**, 9 `Waiting` | 4.409 m (119) | 20.0 m | 12.52 | 54.883 | 30 |
| +6 s | **3.517 m** (106) | **1.86** | **63.317**, 26 `Waiting` | 4.034 m (107) | 27.1 m | 12.52 | 54.883 | 30 |

"Before" is the commit before the change, flown with the same runner; up to +1.5 s the two
are the same flight, tick for tick (the rule never fires there: no agent is ever tier 1).
Before, at +4 s, 106 chose `brake` from 29.5 s to 37.0 s and stood at 0.07 m/s, 1.25 m from
the intruder's swept track, when the intruder went by at 37.3 s. After, every run has
every status `Valid` on all 32,940 agent-ticks and no `Waiting`; 106 is the only agent that
is ever without a clean stop, for 30 to 46 ticks (1.5 s to 2.3 s) while it crosses; the
smallest gap to the intruder over all thirteen schedules is 4.034 m; and from +3.2 s on the
whole school is across before the intruder arrives (the closest agents are then the last
rows: 126, 125, 119, 107). Shifts of +7, +8 and +10 s give 3.952 m, 4.321 m and 14.0 m.

One drone and one vessel (radius 8 m, 10 m/s, crossing the drone's line at right angles;
`tests/test_crossing.cpp`), the vessel timed from 4 s ahead of the drone at the crossing
point to 10 s behind it in steps of 0.25 s, realised at 60 Hz:

| Vessel at the crossing point | What the drone does | Swept gap |
|---|---|---|
| 4 s to 2 s before the drone | flies on behind it at 13.25 m/s | 21.6 m to 5.64 m |
| 1.75 s before to level | eases off (13.2 m/s down to 12.2 m/s) and passes behind it | 4.68 m to 4.24 m |
| 0.25 s to 1.5 s after | gives way: brakes to between 4.6 m/s and 2.0 m/s and passes behind it | 1.83, 1.63, 1.28, 1.25, 2.47, 2.12 m |
| 1.75 s to 10 s after | flies on ahead of it at 13.25 m/s | 4.64 m, 4.72 m, 5.68 m, then 8 m more per second |

Before the change the same test file, built against the previous commit, fails 80
assertions in five of its seven cases: the drone braked for every timing from 1.5 s to 7 s
after, from 3.5 s on to a stand (0.00 m/s to 0.06 m/s), and let the vessel by at 1.25 m to
3.5 m.

The third row is what is left of risk 5: where the conflict is real and the drone gives
way, it still waits as close to the track as the required gap allows (1.25 m planned,
1.252 m realised), because a stop at the required gap is a clean stop there.

**The hard encounter for first review.** Agent 101 starts 12 m directly behind 107. In A02
it out-accelerates 107 by 1.35 m/s² and uses up the 3.9 m of slack in about 2.4 s. The pair
sits in a corner lane with the same offset from the centroid, so the side rule sends the
more able one (101) outward, toward −x and −z, where nothing is in its way.

---

## 10. The other acceptance cases

**A02, agent 107 at 0.5 m/s².** Planning acceleration 0.45, contingency brake 0.425, arrival
brake 0.3 m/s². Leg cap sqrt(2 · 0.3 · 0.2 · 500) = **7.75 m/s** against 13.3 for the
others: it flies slower and falls behind, by construction. Acceleration 17.2 s (67 m);
contingency stop 71 m; arrival curve from 110 m out, 31 s; turn back after the obstacle on
a 133 m radius, 47 m of arc, inside the 240 m that remain. Predicted finish about **93 s**
against 150 s. It is out of the others' 30 m neighbour range after about 7 s, so the school
does not wait for it. Its berth (−12, 488, −6) lies 12 m *beyond* 101's, which will be holding
when it arrives: it must go round a parked lane-mate. The side rule gives the outward pass
to the one that is not holding, and the outward diagonal keeps 12 m or more from 101, 108,
109 and 113. (As flown since the route round taken berths of section 4.3: it passes under
the school, 6.5 m clear of the parked 101, and comes up into its berth from below.) This berth entry is an explicit regression test: 107 must arrive without
reaching `Blocked` and without displacing any holding agent. Comparing its selected speed
and realised gaps with the A01 baseline is the "what the weakest drone did" evidence.

**A03.** Two ungrouped agents with exchanged destinations share rest velocity zero, so the
invariant applies. At ±80 m and ±8 m/s the brake-outs (18.8 m each) are far apart; check N
sees the pair at 115 m (7.2 s). The miss is exactly zero, so the side comes from the lower
id's lateral axis, mirrored exactly; the first to decide takes the required distance plus
its share of the comfort margin on a tangent candidate, the second adds its share. Nothing
refers to a world axis, so the vertical permutation behaves the same way (not as a mirror
image: the seeded axis is a fixed vector, and the test should say so). The ballistic
variant makes the second body `Uncontrolled`: share 1, checks F and N, horizon
4 + 16/(2 · 0.7 · 1.8) = 10.3 s. At ±5 m the surface gap is 3.4 m and closes at 16 m/s: the
1 m gap is lost in 0.15 s (the planning gap in 0.12 s) and contact follows at 0.21 s, while
a stop needs 18.8 m each.
With a fresh Memory every candidate is tier 4 (or 3 against the ballistic body): both get
`UnavoidableConflict` on the first decision with a finite order that maximises the
remaining gap. The A03 acceleration and speed limits are not given in the brief; the school
limits are assumed.

**A04.** Escorts are an `Escort` group whose frame is the leader (`anchor_kind` Agent or
Contact, or a track); their rest velocity is the leader's, so "stop" means "match the
leader". Splitting four off is a change of `Agent::group` (`Moved` events; memory, sides
and plans carried, a new leg begun). The new group's rest velocity differs; step 4 of the
selection keeps each old contingency until the new one is clear. Changing the target's
velocity is just a new frame velocity. Recombining restores the group id, and each returns
to its slot on the leader's *current* track; a slotless escort takes the bearing it has
when it rejoins, so supply slots where "the same station" matters. The second swarm is in
the same snapshot with another rest velocity: checks F and N both ways (a holding agent
skips check N only against an agent that is itself flying, section 4.10). Same-tick join and
leave is resolved in id order. Orders are accelerations from the realised state, so there
is no pose jump.

**A05.** Save and replay is a copy of `Memory`. Shuffles, render rates and origin shift are
covered in section 6; each bad input maps to a row of the table in section 2.

The paragraphs above are the predictions the design was frozen with. What was flown, with
the measured numbers and where they differ, is in section 15 ("Acceptance A02 to A05").

---

## 11. How the review concerns were resolved

| Concern | Resolution |
|---|---|
| Guarantee void when the rest velocity changes (A04) | Selection step 4: the old rest velocity stays certified until a brake-out to the new one passes; status `Waiting` / `RestTransition`, never a conflict for that reason alone. |
| Late arrival past a parked lane-mate; settled agents must not be displaced | Holding agents take no avoidance share and ignore the intents of cooperating agents that go round them (section 4.10); group-outward side rule; analytic tangent candidates; regression test named in section 10. |
| Far go-to and uncapped jetselect braking | No go-to in release A. Velocity orders to the berth, `Hold` only after arrival, executed by a capped pilot-side tracker. |
| Candidate chatter | `repeat` candidate, change-of-intent cost, coast hysteresis, tie band. The runner counts acceleration-direction reversals per agent. |
| Weak-agent cruise was a hard-coded length | Leg cap derived from the leg and the agent's own braking (`brake_leg_fraction`). |
| Crowded cost | Check order I, F, N with early exit; other bodies' paths built once per tick; a conservative test before every sweep, and result-neutral culls made of it (4.7); lazy cut-off; `Result::candidates_evaluated` and `pair_checks` for the benchmark. No grid. |
| No snapshot freshness input | `Clock::snapshot_age`, `Frame::age`, `Contact::age` in seconds; whole-snapshot staleness rejects, a stale target is a per-group status. |
| Data-dependent rejection (pair pool, debug slots, config fingerprint) | None of the three exists. Capacity is counts only; debug truncates; Config may change. |
| `no_id = 0`; shared id space; input-index output | `no_id` is the maximum; separate spaces with an `Entity` tag; output in ascending id. |
| One missed tick stops the school | `order_grace_ticks` (default 1), certified as extra hold in every contingency. |
| Pass-latch overflow claimed harmless | Table of 8; eviction replaces the stalest entry and is counted in `Result::side_evictions`. |
| Style carried solver policy | `Style` is art direction only. Fractions, margins and horizons are `Config`. |
| Flying at the hard limits | Speed 0.95, acceleration 0.90, braking 0.85 of the limits; the runner asserts realised peaks. |
| First tick has no certified plan | An agent without a plan is treated as "brake now" by checks I and F; A03 and A04 start that way and must yield `Valid`, with `UnavoidableConflict` only in the ±5 m case. Check N takes its preference as its intent, so nobody plans round a stop that nobody means to make. |
| Stopping in a crossing vessel's path | Check F and the tier 0 over tier 1 preference; a stop only counts as clean from a moving body if it keeps as far from it as flying on would (4.7). |
| Validation must not share a bug with the library | The swept-clearance checker in `host/` is written independently of `sweep.cpp`. |

Two concerns are **not** solved by design and are carried as risks: the cost in a crowded
84-agent scene, and gridlock among three or more agents.

---

## 12. Known risks

1. **Every acceptance case passes on one scene each, one seed, one host.** Section 15 has
   the runs. A02 to A05 are now batteries with their own assertions (`host/cases.h`), run
   by ctest, and their traces were read as A01's were; A04 is a mission of this host's own
   making, because the brief gives it no numbers. The fixes that made them pass (the
   intents of A01, the progress measure of 4.9) were found on these scenes; they are
   general (none reads an id, a position or a scene constant), but they have only been
   flown here. What the cases do not show is listed with them in section 15: the A02
   intruder never makes the weak member itself give way, A04 has no rotating frame, no
   `Traffic`-kind anchor and no agent as leader, and the unavoidable pair is one geometry.
2. **Cost when crowded.** One reference sweep per body per agent per tick is 7,500 sweeps
   for 84 agents before any candidate is evaluated. The provisional 2 ms p95 is at risk in
   crowded scenes; the levers are a cheaper far-field cull, fewer direction candidates, and
   only then a spatial index. Benchmarked since ([benchmark.md](benchmark.md)), and again
   on the merged code: the target is missed at 84 agents even when they hardly interact
   (p95 3.9 ms sparse, 14.6 ms crowded, GCC), because every body is swept about twice per
   agent per tick however far away it is; 256 agents cost 28 ms to 47 ms median. No heap
   allocation in any tick. **Since then** `step()` was made faster without changing a result (4.7,
   "Certainly clear"): p95 0.70 ms sparse, which meets the target, and 4.6 ms crowded, which does
   not; 256 agents 4.2 ms and 6.9 ms median. What is left in the crowded scene is work whose
   result is used. The levers that remain all change decisions (deciding for half the agents each
   tick, a ceiling on the candidates, fewer directions, a shorter look-ahead) and none is taken;
   [benchmark.md](benchmark.md#what-is-left) lists them.
3. **Low ids do more.** The fixed decision order gives low ids precedence in every tie and
   more of the dodging. Deterministic and stable, visibly asymmetric. Rotating the order
   would trade this for oscillation risk and is not proposed.
4. **Late, hard avoidance if the comfort cost is mistuned.** Check I alone only reacts when
   brake-outs touch. Early, gentle behaviour depends on check N, the tangent candidates and
   weights that are guesses. The weights are still the frozen ones; what the flights
   changed is what they multiply (section 4.7). Comfort no longer charges a gap that is
   already missing, so nothing in the selection opens a gap that is inside the comfort
   distance but outside the required one; only separation does, and `precise()` has little
   of it.
5. **Crossing traffic: giving way at the bare gap, and crossing without a clean stop.**
   The measured defect is closed: with the A01 intruder 2.5 s to 6 s late, agent 106 braked,
   from +4 s on to a stand 1.25 m from the intruder's swept track, although its own
   crossing was predicted clear by seconds. A stop that is a closer call than the flight it
   replaces no longer counts as clean (section 4.7), and on shifts of −3 s to +6 s no agent
   stops for the intruder and none comes nearer to it than 4.03 m (section 9). Two things
   remain, both by construction. (a) Where the conflict is real (a vessel 0.25 s to 1.5 s
   behind a lone drone at the crossing point) the drone gives way and waits as close as the
   required gap allows: 1.25 m realised. Nothing asks a stop for more room than that when
   flying on would be worse. (b) Crossing ahead of a vessel means 1.5 s to 2.7 s as tier 1
   (`NoCleanStop`): an emergency stop in that window would end on the track, with the
   vessel due there within `traffic_dwell` of the agent's coming to rest. That was true of every agent that crossed ahead of a vessel
   before, but then only when no stop short of the track existed; now it is chosen
   whenever the flight keeps more room than the stop would. A vessel whose stopping place
   is swept later than `traffic_dwell` (4 s) after the agent's own brake-out never counted
   and does not count now. The rule also takes G from the vessel's *announced* track: a
   vessel that speeds up inside its declared uncertainty is covered by the growth of its
   radius, one that turns outside it is not (section 5, not claimed).
6. **Brake-to-rest is conservative in columns** behind a weaker agent: the follower is held
   to the pace its own brake-out allows until it overtakes.
7. **Moving and rotating frames.** Agents of groups with different rest velocities are only
   predicted over a finite horizon. A hard-turning leader, or a fast-spinning formation
   frame, erodes the guarantee for its own escorts (assumption 6).
8. **Hold on a jetselect pilot.** The capped tracker now exists (`examples/jetselect/`) and
   was measured in A01: 0.140 m from the point to keep at most, 0.28 position tolerances
   against the 1.5 the hold allowance certifies. That is with a perfectly known body. With
   the body 60 % heavier than jetselect is told it was 0.26 m, with thrust caps at a tenth
   0.39 m (section 15); neither is a disturbance model, and a Hold on a moving or rotating
   frame (A03, A04) has not been flown through jetselect.
9. **Response time is modelled crudely**, as extra hold before the expiry brake. A pilot
   with a slow thrust response also lags inside the commit: the paths that are checked
   change acceleration at once. That part is left to the tracking tolerance (the plan is
   re-based on the realised state every tick; a lagging thrust moved the one-tick planned
   position by at most 1.8 mm in the school flights of section 15) and it is not derated any more
   (4.11). What is shown on realised trajectories is this: a pilot whose orders take hold
   four ticks late and whose thrust needs 0, 0.3 or 1.0 s to swing across its range comes to
   rest, when the orders stop, no further on than the contingency certified at the last
   tick, and flies among the school with the clearances of section 15. A pilot that waits
   out the whole response time and then jumps (a pure delay) stops exactly on that
   contingency; one that brakes sooner stops short of it on the same line, which the checks
   treat as covered without proving it for every pair.
10. **Escort stations from bearings.** Two slotless escorts whose bearings are closer than
    the hard spacing cannot both settle; the group never reports ready. Supply slots.
11. **Detours are one sphere at a time.** Clustered obstacles report `needs_new_route`
    early. That is the stated limit of A6.
12. **Compound proxies on spinning bodies** fall back to the bounding sphere. Conservative;
    it may block approaches release B needs. Sides, tangent candidates and the detour's
    turn still go by the bounding sphere (section 4.5), so an agent is steered *round* a
    compound body wider than its spheres require whenever it has to be steered at all; it
    is only never kept out of a gap it can fly through on its own line.
13. **Whole-tick rejection** for one bad track stalls guidance for everyone until orders
    expire. Per-entity quarantine is possible later without an API change (it would turn a
    rejection into a per-agent status).
14. **Memory is a quarter megabyte** at default capacity and must not sit on a small stack.
    Every translation unit must agree on the capacity macros; the CMake target exports them.
15. **MSVC and AppleClang are built in CI only.** The flags mirror jetselect's (`/W4 /WX
    /permissive- /GR- /fp:precise`, `_HAS_EXCEPTIONS=0`). `.github/workflows/ci.yml` builds
    and tests with GCC, Clang, Clang with ASan and UBSan, MSVC and AppleClang, with jetselect
    fetched at the pinned revision, and builds the engine-free Unreal tests with GCC and
    MSVC. One more GCC job sweeps every pair the clear-pair bound calls clear. It has run, and all
    ten jobs passed at `5a6932a`, the acceptance cases A02 to A05 included.
    No measured number in this record comes from MSVC or AppleClang, and nothing has been
    compiled against Unreal here. Locally the whole suite, the JetSelect flights and the
    benchmark's smoke case included, passes in a Debug build under GCC's ASan and UBSan
    (`-fsanitize=address,undefined -fno-sanitize-recover=all`; 469 of 469 at `e725bba`, and the reference
    A01 baseline and crossing fly to the Release hashes); Clang's sanitizer runtime was not installed. A
    read-through for MSVC found one certain failure outside the core (`std::fopen` in
    `examples/school.cpp` is C4996 under `/WX`; silenced for that target). Three things that
    read-through and the Unreal packaging turned up are closed: the core now compiles as a
    single translation unit, which the build checks (`flightweave_unity_check`; three
    helpers shared a name across unnamed namespaces, a redefinition once UnrealBuildTool
    merges a module's sources); no test holds a `Memory` in its stack frame any more; and
    the wall-clock ceiling in `tests/test_geometry.cpp` (0.7 s; 0.30 s was measured in the
    sanitised Debug build, so a loaded runner could have failed it) is now 20 s, wide enough
    to catch only a refinement that runs away. The `/W4`-only diagnostics in the core (C4127,
    C4702, C4701) are now exercised by the MSVC job, which builds with `/W4 /WX`.
16. **Braking stronger than acceleration** is closed (4.1): a candidate is shortened to
    what lasts the whole period, and the order's cap covers the braking share. What remains
    is its cost: 20 bisection steps for a candidate of such an agent that would pass rest
    or turn its heading far within the period, and nothing for anyone else. The body-axis
    box, in turn, is paid for with a conservative expiry brake (its smallest face).
17. **No leg-start in Memory.** The first run of a route is reconstructed from the slot
    offset (section 4.3), not from where the leg began.
18. **The flock terms alone still balance inside the comfort distance.** With the defaults
    of `loose()` cohesion and separation balance at 0.8 · spacing = 9.6 m between centres,
    and the comfort distance of two 3.3 m drones is 10.1 m. The selection therefore still
    declines part of what style asks for: in the A01 baseline agents coast on `repeat`
    with the reason "avoiding an agent" on 4,140 of 32,940 agent-ticks. It is quiet (no
    thrust, no heading change above 0.5°), but the reason string overstates what happens.
    A separation kernel that reaches full strength well inside `spacing` would move the
    balance outside the comfort distance; that changes a documented formula and was left.
19. **A follower closing on a slower leader chatters on check I.** At the edge of the
    invariant every new plan fails by one tick's closing, and the candidate set has no
    gentle way to slow down along the heading (the axis and corner candidates are at full
    acceleration), so the agent alternates `keep`, one tick at 1.8 m/s² and a coast. With
    the frozen cohesion this was agent 107 for five seconds; with 0.1 the A01 flights have
    two isolated one-tick bursts each (agents 103 and 106, near the ring). The cause is not
    removed, only the closing speed that fed it. A02's column behind the weak member is
    where it should be looked for next.
20. **An intent stops where its target is now going.** `IntentStop` extrapolates the
    target with its present velocity and assumes the arrival brake. An agent whose target
    is about to be moved announces a stop it will not make; the announcement is corrected
    at the next tick, and checks I and F do not depend on it.
21. **A late member could strand itself inside its own formation.** Found by the benchmark's
    crowded scene ([benchmark.md](benchmark.md), "Failure found"): a School member that
    arrived after the ranks between it and its berth had filled flew into the back of
    the parked block at 12 m pitch, stopped, blocked a neighbour's berth and stayed `Blocked`
    with `host_assist` until the run ended. Clearance was kept; it was a liveness failure:
    2 of 86, 3 of 88 and 11 of 256 agents on the code before the fix, one of the eleven an
    ungrouped agent with a fixed destination. What was missing was a route to a berth round
    occupied berths, and a way for two agents that shut each other in to come apart.
    **Answered, not closed,** by the route of section 4.3, the stand-off and the squeeze
    (4.9, 4.7) and the second bound of check I (4.7). The scene is chaotic (a millimetre
    changes who strands), so it was judged over shifts of the start: at 86, 88, 120, 200
    and 256 agents and eight shifts each, every agent arrives in 38 of 40 flights where it
    was 4 of 40, and 3 agents strand where it was 138. With 96, 140, 160 and 240 agents
    added it is 65 of 72 flights and 13 agents (60 and 27 with the route alone, 66 and 9 with
    the stand-off as first written: too close to call); smallest
    swept gap of any of them 1.510 m against 1 m required. The unshifted flights at 86, 88,
    120, 200 and 256 all arrive in full. The table is in
    [benchmark.md](benchmark.md#failure-found-agents-stranded-inside-their-own-formation).
    A02's weak member, the one case of it in the acceptance flights, is led under the
    school and up into its berth (101.1 s; it took 97.9 s past the parked 101).
    **What remains.** The route is a preference laid on where owners are *now*; it does not
    schedule them. An agent that enters a block while it fills can still end shut in between
    berths that are held, and a holder does not move for it. It stops, keeps its clearance,
    and reports `Blocked` with `host_assist` and the agent in its way, as did all 13. A
    berth that is enclosed on every side cannot be reached by any route either. For both the
    remedy is the host's, and it is flown: `fwhost::BerthExchange` (`host/`, `reassign.h`)
    gives the blocked agent the berth of the holder in its way and sends that holder on
    toward the berth that could not be reached, handing on along the line. With it every
    agent of the seven flights that still strand arrives (tests `crowded.honest_*`,
    `crowded.exchange_*` and `tests/test_berth_route.cpp`). Letting a holder give up its
    berth by itself would do the same inside the library; that is a decision about who owns
    a berth, which is the host's, and was not taken here.

22. **Giving way is local, and for one track at a time** (section 4.12). The stand-off is
    the nearest point clear of the track of the body that arrives first. It may lie in the
    way of a second body, on a neighbour's berth or inside an obstacle; the agent then
    goes as far as selection lets it and the old late reaction is what remains
    (`UnavoidableConflict` a few seconds ahead). A body that turns onto a station inside
    the look-ahead is answered from that tick, which can be too late. An agent without a
    goal has no station to give up and reacts as before, about 4 s ahead. Of two agents on
    station in different frames the lower rank (priority, then id) leaves, every time. On
    a rotating frame the stand-off is laid out for the station's present velocity.
    Whole scenes were only flown by a random generator: in 50 scenes of a group on station
    driving through a parked school, unreported losses of clearance went from 34 to 0 and
    agent-ticks of `UnavoidableConflict` from 599 to 32. The 32 are not explained.

23. **After a loss of authority the stop is flown at the planning brake, straight.** In
    the scene of section 4.11 (authority 1.0 to 0.3 at 6.9 m/s, 34.7 m from the berth) the
    conflict is reported at once and the agent then flies a `Stop` at 0.51 m/s², 85 % of
    what is left, and comes to rest 8.67 m inside the obstacle's surface. Before the fix
    the order asked for 1.7 m/s², the pilot gave the 0.6 m/s² it had, and the body ended
    2.05 m inside: unreported until the last second, but shallower. No candidate uses the
    margin between the planning brake and the body's limit in an emergency, and at tier 4
    no candidate steered round the obstacle (none was looked for by hand either). The 7 s
    of warning are for the host.

---

## 13. Left for releases B and C

**Release B is designed and not implemented: [design-b.md](design-b.md).** Its interface is in the
public headers (`docking.h`, `assign.h`), its modules are specified in `core/src/` and are stubs
(`FLIGHTWEAVE_STUB`): `step()` refuses a snapshot that uses sockets, `assign()` says
`NotImplemented`. The hooks release A had reserved for it are taken up as follows; for release C no
function is declared.

| Hook | Where | For |
|---|---|---|
| `OrderKind::Approach` | `status.h` | B: a motion of the body origin beside a turning body, with an attitude and its own way out |
| `Phase::Staging`, `Align`, `FinalApproach`, `ReadyToLatch` | `status.h` | B: approach progression; `Withdraw` and `ReadyToRelease` were added |
| `Guidance::has_orientation`, `orientation`, `control_point`, `target_offset`, `anchor_*` | `guidance.h` | B: the docked attitude, the shoe, the socket |
| `FlightState::Excluded` | `snapshot.h` | B: the lock acknowledgement. The library makes the owner large enough for its docked agents |
| `Frame` with orientation and angular velocity; `point_position`, `point_velocity` | `snapshot.h`, `math.h` | B: p + R r and v + ω × R r for sockets (B01) |
| `GroupReport::unmatched` | `report.h` | B: unmatched members |
| `Snapshot::sockets`, `Agent::docking` | `snapshot.h`, `docking.h` | B: sockets, and what the host asks of an agent about one |
| `Limits::sockets`, `Limits::docking` | `types.h` | B: workspace of `step()`. `assign()` has scratch of its own |
| `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE`, pinned revision, `FLIGHTWEAVE_JETSELECT_SOURCE_DIR` | `CMakeLists.txt` | A: `examples/jetselect/` (section 8). C: the adapter is a separate target `flightweave_assembly` linking `jetselect::jetselect`; the core never does |

Deliberately out of A: sockets and assignment, approach axes and corridors with occupancy,
a rotating-frame approach constraint, contact right-of-way headway (every contact already
has absolute right of way), per-entity quarantine, a spatial index, cross-version Memory
migration, a finished Unreal plugin. (`unreal/` holds a thin integration example: its
engine-free unit, frame and order boundary is compiled and tested without Unreal, its
subsystem and component have never been compiled against the engine; `unreal/README.md` says
exactly which is which.)

---

## 14. Module split

Internal headers (`core/src/*.h`) carry the specification of every function; each `.cpp`
belongs to exactly one module. `model.h` (shared types) and `arena.h` are read by everyone
and changed only by agreement.

| Module | Files | Depends on |
|---|---|---|
| hashing | `hashing.cpp` | — |
| memory | `memory.cpp` | hashing |
| describe | `describe.cpp` (complete) | — |
| canonical | `canonical.cpp` | — |
| validate | `validate.cpp` (`checks.h`) | canonical |
| host | `host/` (not part of the core) | public headers only |
| arena | `arena.cpp` | — |
| resolve | `resolve.cpp` | canonical, hashing |
| membership | `membership.cpp` | canonical, hashing |
| limits | `planning_limits.cpp` | — |
| path | `path.cpp` | — |
| sweep | `sweep.cpp` | path |
| bounds | `bounds.cpp` | — |
| sides | `sides.cpp` | hashing |
| arrival | `arrival.cpp` | — |
| route | `route.cpp` | — |
| flock | `flock.cpp` | hashing |
| detour | `detour.cpp` | route, hashing |
| berth | `berth.cpp` | arrival, detour (`segment_blocked`), progress (`backing_out`), select (`required_gap`) |
| giveway | `giveway.cpp` | arrival, hashing, select (`required_gap`) |
| preferred | `preferred.cpp` | arrival, route, flock, detour, berth, progress, hashing |
| candidates | `candidates.cpp` | limits, path (in-flight schedule), detour (tangent), hashing |
| select | `select.cpp` | candidates, path, sweep, bounds, sides |
| progress | `progress.cpp` | sides, arrival |
| orders | `orders.cpp` | path, arrival |
| diagnostics | `diagnostics.cpp` | limits |
| pilot | `pilot.cpp` | hashing |
| step | `step.cpp` | everything |

No stub of release A is left; those that `grep -rn FLIGHTWEAVE_STUB core/src` finds are release B's
([design-b.md](design-b.md#13-modules-and-integration) has its modules). Tests may include
internal headers (`core/src` on the include path), as jetselect's do; that is why the
planning-limits header is not called `limits.h`, which would hide the C header of that name.

**Build.**

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build

Options: `FLIGHTWEAVE_BUILD_TESTS`, `FLIGHTWEAVE_BUILD_EXAMPLES` (on when top level),
`FLIGHTWEAVE_BUILD_BENCHMARKS`, `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE` (off),
`FLIGHTWEAVE_CHECK_HEADERS` (every public and internal header compiled on its own under the
strict flags, and the whole core compiled as one translation unit,
`flightweave_unity_check`, because that is how UnrealBuildTool compiles a module unless
told otherwise), `FLIGHTWEAVE_BUILD_UNREAL_TESTS` (the engine-free boundary of `unreal/`),
`FLIGHTWEAVE_MAX_AGENTS`, `FLIGHTWEAVE_MAX_GROUPS`. `tests/`, `examples/` and
`tools/` are picked up when they exist. `host/` is the reference host (scenario loader,
acceleration-limited simulator, reference pilot, independent clearance checker, acceptance
evaluation); `examples/school.cpp` builds `flightweave_school`, and
its A01 runs (baseline, and crossing with `--shift auto`) and one run per case for A02 to
A05 (`--case a02` ... `a05`: `host/cases.h`, with `host/mission.h` for A04) are registered
with ctest under the label `acceptance`. A03 and A04 are also flown inside the unit test
program (`tests/test_flight_cases.cpp`), together with tests that the mission checker
fails a recording with a pose jump, an overlap, a missing order, an unreported membership
change or a home held at zero velocity.
`bench/` builds `flightweave_benchmark` when `FLIGHTWEAVE_BUILD_BENCHMARKS` is on
([benchmark.md](benchmark.md)); its smallest case is registered with ctest under the label
`benchmark` and asserts no rejected tick and no allocation inside `step()`, not a timing.

With `-DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON` the build also takes jetselect, from
`-DFLIGHTWEAVE_JETSELECT_SOURCE_DIR=<checkout>` or else fetched at the pinned revision
`FLIGHTWEAVE_JETSELECT_REVISION` (both ways were built; the runner's first line says which
revision it was built from, and CMake warns when a checkout is not the pinned one).
`examples/jetselect/` then builds `flightweave_jetselect_host` (the drone of
`fixtures/hardware.json` as a `jetselect::Ship`, rigid-body integration, the JetSelect
pilot), the runner `flightweave_school_jetselect`, and `flightweave_jetselect_tests`; the
runner's two A01 runs are registered as `acceptance.a01_school_jetselect_baseline` and
`acceptance.a01_school_jetselect_crossing`. These are the only targets that link
jetselect. `examples/jetselect/README.md` has the commands.

**Provenance.** No third-party code is incorporated. The splitmix64 finaliser constants are
public domain (S. Vigna). The design draws on published ideas (Reynolds' flocking terms,
velocity-obstacle reasoning, brake-contingency planning); no ORCA or AVO code is used or
needed. Catch2 (BSL-1.0) is a test-only dependency fetched at configure time, as in
jetselect. The repository does not yet state a licence for flightweave itself.

---

## 15. Integration record

What changed between the frozen design and the integrated code, in one place. Each item is
also stated where it belongs above or in the header named.

**Contract changes.**

| Change | Where |
|---|---|
| `core/src/limits.h` renamed `planning_limits.h` (it hid `<limits.h>` from tests) | build |
| `Guidance::acceleration_cap` = max(planning acceleration, planning share of the braking, fallback brake) | `guidance.h`, 4.1 |
| Latency ticks = ceil(x − 1e-9) in planning and in validation | 4.1, `checks.h` |
| Workspace must cover `max(snapshot agents, previous.agent_count)`; laid out at `bind()` with fixed places | `step.h`, `workspace.h`, section 6 |
| Canonical problem order has ids after capacity; one report per (problem, entity, id); magnitude ceiling 1e12; strict finiteness; `MemoryAliased` named first | section 2, `validate.h`, `checks.h` |
| `step()` rejects through `check_snapshot`, the function `validate()` is | section 3 |
| `TickStatus::Degraded` also when a group report has `needs_new_route`, `corridor_blocked`, `target_missing` or `target_stale` | `step.cpp` |
| `Result::worst` covers every order, so an uncontrolled body shows `NoControl` there while the status stays `Ok` | `diagnostics.h` |
| One definition of the orders in flight: `in_flight_schedule` | `path.h` |
| A Hold plan rides its slot only while still holding on a resolving target | `path.h`, 4.10 |
| Effort cost relative to the preferred acceleration; `keep` announces what it flies; tangent widened by the ramp; check I margin of two sweep tolerances for new plans; rest-velocity retry on tiers 1, 3, 4 | 4.6, 4.7, `candidates.h`, `select.h` |
| `select()` publishes the chosen rest velocity in `AgentView::rest_velocity` | `model.h`, 4.7 |
| Compound proxies are used end to end (checks, limiting gap, comfort, detour blocking); a sphere outside its owner's bounding radius is `ProxyRangeInvalid`; workspace scratch is two `SphereAt` per snapshot sphere, inside the published 64 bytes | 4.5, 4.3, `types.h`, `arena.h` |
| Tier 4 against a contact reports `ConflictImminent` | 4.7, `status.h` |
| Stall: never within `progress_epsilon` of the target; waypoint reached is progress; flip retried, detour normal flipped with the side; `arrived` hysteresis | 4.9, 4.10, `progress.h` |
| Hold plans exempt from tracking-error and achieved-acceleration derating; stopping-distance floor | 4.1, 4.11 |
| Detour escape direction graded inside the sphere; flock cohesion slot-relative, separation real; first route run from the slot offset; no-goal preference is the present velocity | 4.3 |
| Sweep result semantics; relative-rest tails; growing radii need a finite horizon | 4.5, `sweep.h` |
| Hasher feeds words bytewise; order hash is a sum of mixed digests (`channel::order_digest`) | section 6, `hashing.h` |
| Event fields: Appeared `{agent, no_id, no_id}`, Disappeared `{agent, remembered group, no_id}`, Retargeted `{no_id, no_id, group}` | `status.h` |
| The independent clearance checker lives in `host/`, not `tools/` | section 5 |
| **After the first flight (A01 work):** an intent stops for its target (`IntentStop`); `max_path_segments` is latency + 4 | 4.4, `path.h`, `model.h` |
| `repeat` flies toward the intent it repeats; every candidate's intent, `keep`'s too, is built from what it flies; a tangent uses the limiter's velocity at the closest approach | 4.6, `candidates.h`, `select.cpp` |
| Velocity costs normalised by the speed asked for (floor 0.5 m/s), not by cruise | 4.7, `candidates.h` |
| Comfort charges only the gap a candidate loses on the present one | 4.7, `select.h` |
| The intent cull holds only until a candidate's stop begins to brake | 4.7, `select.h` |
| `Style::loose()` cohesion 0.3 → 0.1 | section 7, `style.h` |
| A01 baseline and crossing registered with ctest by default (label `acceptance`) | section 14, `examples/CMakeLists.txt` |
| Reference host: `CoreCoordinator` records `step()` wall time and, on request, the `AgentDebug` records; runner option `--debug` | `host/README.md` |

| **After acceptance:** candidates are shortened with `sustained_acceleration`; the expiry brake of a boxed agent is its smallest face; the achieved acceleration is judged per run of steady orders (`AgentMemory::settling`, `settled_order`, `settled_tick`; `memory_version` 2) | 4.1, 4.11, `planning_limits.h`, `memory.h` |
| An agent without a plan announces its preference as its intent (`first_intent`) | 4.7, `path.h`, `step.cpp` |
| **After the merge of the example, the benchmark and the Unreal boundary:** a stalled order (`Waiting`, sidestep, flip, `Blocked`) whose own manoeuvre names no limiter names what its preferred manoeuvre ran into, and that is what the stall ladder remembers | 4.9, `orders.h` |
| `has_goal`, `Named` and `name_of` are defined once, in `model.h`; the core compiles as a single translation unit and `flightweave_unity_check` builds it that way | section 14, `model.h`, `CMakeLists.txt` |

Not changed although raised: no leg-start field was added to `AgentMemory` (risk 17); the
default `max_snapshot_age` stays 0.25 s (section 2 says when it binds).

**A01 flights.** `flightweave_school fixtures/school.json`, reference host at 60 Hz physics
and 20 Hz coordination, seed 47031, GCC 13 and Clang 18 Release (identical state hashes in
every row). Each row adds its change to the ones above it; the last row is the code as it
stands. The checker and its thresholds are the ones of the first flight.

| Flight (baseline, no crossing) | Arrived, last arrival | Smallest gap | `Waiting` / `Blocked` agent-ticks | Largest tracking error |
|---|---|---|---|---|
| 1. As integrated (`f18eb022d8aa1858`) | 27 of 30 (104, 110, 124 never) | 1.510 m | 2,465 / 843 | 0.39 m |
| 2. Intents stop for the target; `repeat` and `keep` announce what they fly | 30, 87.6 s | 1.511 m | 520 / 775 | 0.31 m |
| 3. Velocity costs against the speed asked for | 30, 69.0 s | 1.860 m | 602 / 11 | 0.50 m |
| 4. Comfort charges the loss only; tangent round the velocity at closest approach (`f807987a4054c9f8`) | 30, 55.6 s | 3.095 m | 0 / 0 | 0.138 m |
| 5. `loose()` cohesion 0.1 (`25f126c12bc7f6ee`) | 30, 54.9 s | 3.182 m | 0 / 0 | 0.138 m |
| 6. An agent without a plan announces its preference (`47e791267c84e0fa`) | 30, 54.9 s | 3.105 m | 0 / 0 | 0.138 m |

What each flight showed, from the `AgentDebug` records (candidate, tier, limiter per tick):

1. Lane-mates 104 and 110 (berths 12 m apart, one behind the other) ended at rest 2.8 m
   and 5.4 m from their berths with exactly the planning gap between them, each limited by
   the other on check N, and climbed the stall ladder to `Blocked`. The limiter was a
   conflict between two intents that each flew 4 s on through its own berth. Section 4.9
   had argued that a two-agent deadlock could not happen; with intents that never stop it
   can, and that argument now rests on section 4.4.
2. All arrive, late. Agents still reached their berths fast and wide and sorted it out
   through the stall ladder (108 and 114 at 82.7 s and 87.6 s).
3. One slow agent left: 115, traced in section 4.7.
4. Clean arrivals. The transit still showed the school closing up along its length, and
   agent 107 pulsing behind 119 (section 7, risk 19).
5. As accepted at the time; the clean start was still missing (below).
6. Clean start. Compound proxies went in before this flight and left flight 5's hashes as
   they were.

**Re-flown after each later change to the core** (baseline and crossing with
`--shift auto`, both `ctest -L acceptance`; same checker, same thresholds; every status
`Valid` on all 32,940 agent-ticks of every run, no rejected tick, peak acceleration
1.800 m/s²):

| Change | Arrived, last | Agents | Obstacle | Intruder (crossing) | Intruder through the baseline | Tracking error | Hash, baseline / crossing |
|---|---|---|---|---|---|---|---|
| Compound proxies (4.5) | 30, 54.90 s | 3.182 m | 4.268 m | 4.721 m | −0.750 m | 0.138 m | `25f126c12bc7f6ee` / `fea9e2a42fc63553` (unchanged) |
| Clean start (`first_intent`) | 30, 54.88 s | 3.105 m; crossing 3.048 m (104, 110; 39.1 s) | 4.249 m | 4.773 m | −1.131 m | 0.138 m; crossing 0.140 m | `47e791267c84e0fa` / `c39d31f54f9aaa63` |
| Ability (sustained clamp, cap, boxed brake, judged runs) | as above, figure for figure | | | | | | `0f2ac60d42fd12a9` / `71a8370601975698` (Memory gained fields, and they are hashed; the trajectories are the same) |
| The stop that is the closer call (check F, 4.7) | as above, figure for figure | | | | | | `0f2ac60d42fd12a9` / `71a8370601975698` (unchanged) |
| After the merge: one translation unit; a stalled order names what its preference ran into (4.9) | as above, figure for figure | | | | | | `0f2ac60d42fd12a9` / `71a8370601975698` (unchanged: A01 has no stalled tick) |
| A moved target starts a new progress record (4.9) | as above, figure for figure | | | | | | `8932221f9d40bbc9` / `b7e091b62108c326` (Memory gained `last_remaining`, and it is hashed; the orders are the same, tick for tick) |
| Round taken berths (4.3) | as above, figure for figure | | | | | | `9738bdc77ce8885b` / `637dba8a2e9babf3` (Memory gained `berth_blocked`, `berth_direction` and `berth_extra`, and they are hashed; no line to a berth is closed in A01 and the orders are the same, tick for tick) |
| Stand-off, squeeze and `projected_gap` (4.7, 4.9) | as above, figure for figure | | | | | | `faa20218476ba12d` / `4e4dbec2a8bac60e` (Memory gained `stand_off_id` and `stand_off_tick`, and they are hashed; nobody stalls in A01 and the orders are the same, tick for tick) |
| Giving up, a target that was put somewhere else (4.9) | as above, figure for figure | | | | | | `acd1107ecd7b83ab` / `d0c1ee10b6979185` (Memory gained `last_to_target`, and it is hashed) |

**A late intruder** (section 9, "Other schedules"; tests `[crossing]`). Found by flying the
crossing with the intruder's schedule shifted, not by A01: at +2.5 s to +6 s agent 106
braked to the edge of the intruder's track (to 0.07 m/s, 1.252 m from its swept path at
+4 s) and arrived 4.0 s to 8.4 s after the rest. Check F now asks a stop to keep as far
from a moving body as the flight it replaces (4.7). A01 itself is the same flight, tick for
tick and hash for hash (`0f2ac60d42fd12a9` / `71a8370601975698`): no agent in it is ever
tier 1, so the rule never fires. `step()` for 30 agents: median 0.555 ms (baseline) and
0.585 ms (crossing), unchanged.

**Other abilities, flown** (tests `[ability]`; reference pilot at 60 Hz, and for the slow
agent a test pilot that holds every order back by the declared latency and slews its thrust
across its whole range in the declared response time). Three defects were found by flying
and are fixed: the acceleration cap of an agent that brakes harder than it accelerates was
below its own braking orders (the pilot cut every one back and the agent was derated to its
floor within eight ticks); a brake carried through rest asked for the braking rate in what
had become the forward direction (one or two saturated ticks and a derating per reversal);
and every change of order derated an agent with a response time for the lag it had declared
(agent 113 with 0.3 s: down to 0.42 of its limits, 20 `LimitedAuthority` ticks, arriving
6.4 s late; with a carelessly tuned pilot the cascade of deratings ended inside the
obstacle). A fourth was found by reading: the expiry brake of a boxed agent could exceed
its box.

| Flight | Result |
|---|---|
| One agent at 10 m/s sent to a point behind it; acceleration / braking 2 / 4, 1 / 6, 0.5 / 16 m/s² | no saturated tick, scale 1.0, tracking error of moving orders ≤ 1e-6 m, peak acceleration 0.9 × braking, settles |
| The same with 2 / 1 m/s², from 5 m/s | the same; takes 5.56 s or more to reverse |
| Three-way crossing at one point, first agent in turn: school drone, 2 / 4, 2 / 1, boxed (+X 2, −X 1, ±Y 2, ±Z 0.8), latency 4 ticks with response 0.3 s, and with 1.0 s | every order `Valid`, no saturation, scale 1.0, all settle; smallest swept gaps 4.497, 2.972, 4.811, 4.806, 4.422, 4.885 m |
| Boxed agent climbing diagonally at cruise speed, then no more orders | flies its expiry brake (0.68 m/s²) to rest without saturating, tracking error ≤ 1e-6 m |
| Latency 4 ticks, response 0, 0.3, 1.0 s, cruising, then no more orders | at rest no further on than the certified contingency, and not short of it by more than speed × response |
| School (A01 baseline and crossing) with agent 113 at latency 4 ticks and response 0.3 s | acceptance passes; 30 of 30 by 54.88 s; smallest gap 3.108 m, obstacle 4.244 m, intruder 4.753 m; every status `Valid`; 113 arrives at 53.97 s |
| School with 104 slow, 107 at half the brake, 113 at twice the brake, 119 boxed, 125 at 1 / 3 m/s² (scene limit 4 m/s², each agent held to its own) | acceptance passes; 30 of 30, last (the boxed one) at 73.13 s; smallest gap 3.078 m, obstacle 4.266 m, intruder 4.635 m; no saturation, no derating; 113 peaks at 3.22 m/s² |

Two defects of the first flight were not traced to a line and are recorded as such: the
tracking error above the 0.25 m tolerance (0.39 m, then 0.31 m and 0.50 m in flights 2 and
3, on agents that were changing candidate every tick near their berths) is 0.138 m since
flight 4, and agent 124's `Blocked` with no limiter named has not occurred since flight 2.
Both now have a regression test (`tests/test_flight_a01.cpp`): the largest tracking error
any pilot reports stays inside the tolerance, rounding on Velocity, Coast and Stop orders,
and no order is `Blocked` or lacks a reason and, for a stall, a limiter.

**A01 as accepted** (flight 5; `ctest -L acceptance`, plots from `tools/plot_trace.py`).
The table and the list of qualities under it are those of flight 5; what the later changes
did to the figures the runner prints is in the table above.

| Quantity | Baseline | Crossing, nominal schedule | Required |
|---|---|---|---|
| Arrived | 30 of 30, 53.77 s to 54.90 s | 30 of 30, 53.83 s to 54.90 s | all by 90 s |
| Smallest swept gap, agent to agent | 3.182 m (106, 112; 23.7 s) | 3.182 m | 1 m |
| to the obstacle | 4.268 m (112) | 4.268 m | 1 m |
| to the intruder | | 4.721 m (111; 33.1 s) | 1 m |
| Intruder swept through the baseline paths | −0.750 m (106; 33.6 s): it intercepts | | |
| Peak speed, peak acceleration | 13.300 m/s, 1.800 m/s² | the same | 14, 2 |
| Statuses | valid on all 32,940 agent-ticks | the same | no `UnavoidableConflict` |
| Largest tracking error | 0.138 m | 0.138 m | tolerance 0.25 m |
| State hash | `25f126c12bc7f6ee` | `fea9e2a42fc63553` | |

Qualities, measured on the traces and debug records of these two flights:

- *Spread and regroup:* six files on a ring of 50 m (93 m × 101 m across at y = 250, from
  24 m × 12 m), closing onto the berths; one continuous trajectory per id.
- *Early braking:* the arrival brake is under way (speed below 12.5 m/s for good) from
  76 m to 83 m out, at 36.0 s to 36.9 s, and the speed never rises again on the way in.
- *Stable routes:* each agent takes one detour side and keeps it (the detour goes on once
  and off once per agent); no latched passing side is reversed against the same body, and
  no chosen candidate is on the wrong side.
- *No pulsing, no jitter on coasts:* the ordered acceleration reverses direction from one
  coordination tick to the next (both above 0.1 m/s²) twice in the 32,940 agent-ticks of
  the baseline and four times with the intruder. Counting direction changes of the realised
  60 Hz speed with a hysteresis of 0.15 m/s, an agent has none or two besides accelerating
  and braking (26 over the 30 agents, legs of 0.38 m/s at most): the one dip while it turns
  back at the ring, where the velocity cuts the chord to the new heading. Heading changes
  direction by more than 0.5° 60 times over the 30 agents and both axes, five times at most
  for one agent and axis, never twice within 0.67 s: the detour itself, and followers
  drifting alongside a slower leader over several seconds (104 beside 110 is the plainest,
  9.7 m to the side at 36 s and back in trail at its berth). Two isolated bursts of full
  acceleration of one or two ticks remain per flight (agents 103 and 106; risk 19).
- *A clean start.* With a fresh Memory a body that has not decided yet has no plan. Checks
  I and F take it as braking to rest, the only thing that can be certified. Check N used to
  take the same path as its intent, so on tick 0 every row but the front one saw a leader
  12 m ahead that meant to stand still for ever, failed check N on its own preference, and
  15 agents left on a full-acceleration axis or corner candidate (9 on tick 1, 4 on tick 2),
  which put up to 0.15 m/s sideways (agent 101: 0.14 m/s at 0.1 s, 0.31 m of drift by 3 s).
  An undecided agent without a plan now announces its preference (`first_intent`, section
  4.7): all 30 fly `preferred` at tier 0 from tick 0 on, and the largest velocity across an
  agent's first preferred heading in the first half second is 0.0003 m/s. A block of 24
  ungrouped drones leaving from rest keeps velocity components across its course of exactly
  zero (tests `[start]`). The rule only changes a prediction: checks I and F, and with them
  the invariant, are as they were.
- *Local avoidance:* section 9; 19 of 30 agents move less than 5 cm from their baseline
  path when the intruder crosses.

**Checked independently of the runner.** The figures of the table were recomputed from the
60 Hz traces by a separate script (the brief's chord formula over every pair and substep,
the arrival rule, peak speed and acceleration, the intruder's own track against its
constant velocity) and agree to the last digit printed. The intruder is in the snapshot
from tick 440 (22 s) and not before. Ten other seeds (the seed only sets the traits of
section 4.3) pass both runs: 30 of 30 by 54.7 s to 54.9 s, 2.99 m to 3.23 m between agents,
4.4 m to 5.0 m to the intruder, every status `Valid`. In three of them the nominal intruder
would have hit the baseline, in three more `--shift auto` found an intercepting schedule
and that third run passed (4.2 m to 4.8 m), and in four no schedule intercepts: the track
lies at z = 0 between the files of the two layers, and whether a file comes within reach
of it is a matter of a metre or two. The fixture's own seed is on the intercepting side by
0.75 m. An address- and undefined-behaviour-sanitised Debug build gives the same state
hashes. Flight 4 of the table above was flown again from the present code with cohesion
set back to 0.3 and gave its hash, `f807987a4054c9f8`.

**A01 through JetSelect.** `flightweave_school_jetselect` (`examples/jetselect/`; jetselect
`545b50dc4428a94191fae0e29b6f864b791f1b18`, both from a checkout and fetched) flies the same
scenario on the same host: the same simulator loop, snapshot construction, swept checker,
acceptance evaluation and thresholds. Only the pilot differs. Each of the 30 drones is the
rigid body of `fixtures/hardware.json` (4500 kg, centre of mass 0.12 m up the body z axis,
16 trim jets; `Main_01` in the layout with `Availability::Disabled`), with its own
`jetselect::Memory`; `jetselect::step` runs once per body per 60 Hz tick (98,790 calls a
flight) and the nozzle forces it returns are integrated once (section 8). The scene's
14 m/s and 2 m/s² stay what the library plans with; the drone could do 7.5 to 13 m/s².
Registered as `acceptance.a01_school_jetselect_baseline` and `..._crossing` (`--crossing
--shift auto`). GCC 13 and Clang 18 Release print the same figures and hashes, and an
address- and undefined-behaviour-sanitised Debug build passes both registered runs.

The example was written against the core as it stood before the clean start, the `Ability`
work and the late-intruder fix (the table of re-flown flights above). The flights below
are those of the merged code; the first flights are in the last column so that the change
can be seen. It is the change the reference host shows for the same core changes, figure
for figure: the JetSelect flight follows the reference flight, whichever core flies it.

| Quantity | Baseline | Crossing, nominal schedule | Required | First flights, before the merge (baseline; crossing) |
|---|---|---|---|---|
| Result | PASS | PASS | | PASS; PASS |
| Arrived, last arrival | 30 of 30, 54.883 s | 30 of 30, 54.883 s | 30 by 90 s | 30 of 30, 54.900 s; the same |
| Smallest swept gap | 3.105 m (106 vs 112, 23.750 s) | 3.048 m (104 vs 110, 39.067 s) | 1.000 m | 3.182 m (106 vs 112); the same |
| To the obstacle | 4.249 m (109, 23.432 s) | 4.249 m (109) | 1.000 m | 4.268 m (112); the same |
| To the intruder | none | 4.773 m (111, 33.128 s) | 1.000 m | none; 4.721 m (111) |
| Peak speed | 13.3000 m/s | 13.2867 m/s | 14 m/s | 13.3000 m/s; the same |
| Peak acceleration, realised | 1.800000 m/s² | 1.800000 m/s² | 2 m/s² | 1.800000 m/s²; the same |
| Asked of jetselect at most | 1.800000 m/s² | 1.800000 m/s² | | 1.800000 m/s²; the same |
| Saturation: thrusters, pilot limiter | 0, 0 agent physics ticks | 0, 0 | recorded | 0, 0; 0, 0 |
| jetselect status | ok 98,790; all others 0 | ok 98,790; all others 0 | | ok 98,820; the same |
| Tracking, from the reference motion | 2.274e-13 m | 2.274e-13 m | 0.25 m tolerance | 2.274e-13 m; the same |
| Velocity, from the setpoint | 5.498e-15 m/s | 5.511e-15 m/s | | 5.503e-15 m/s; the same |
| Station keeping (Hold) | 0.1379 m, 0.276 position tolerances | 0.1399 m, 0.280 | 1.5 certified | 0.1377 m; 0.1379 m |
| Attitude, from the one to keep | 1.006e-16 degrees | 1.006e-16 degrees | runner fails above 1 degree | 9.035e-17 degrees; the same |
| Main engine | 0 N | 0 N | runner fails above 0 | 0 N; 0 N |
| Trim jets, largest throttle | 0.2360 | 0.2389 | | 0.2338; 0.2392 |
| Impulse, propellant, all bodies | 5.076e+06 N s, 1208.52 kg | 5.103e+06 N s, 1215.04 kg | | 5.082e+06 N s, 1209.92 kg; 5.088e+06 N s, 1211.40 kg |
| `Blocked`, `Waiting`, assist | 0, 0, 0 | 0, 0, 0 | | 0, 0, 0; 0, 0, 0 |
| Status counts | valid 32,940 | valid 32,940 | | valid 32,940; the same |
| State hash | `73e536fd6f47e94d` | `a42bfdc87f8b195a` | | `b122aa4a3ca87925`; `38002d21c670b597` |

The nominal intruder would have hit the JetSelect baseline (gap -1.131 m at agent 106;
-0.750 m in the first flights), so the nominal crossing run is the avoidance run and no
shifted run is added.

What it shows, and what it does not. The JetSelect flight is the reference-host flight:
arrival, gaps and peaks are those of the reference host's row "Ability" above to the last
printed digit, and positions differ from the point-mass run by 4.1e-11 m at most over the
whole flight (6.6e-11 m in the first flights; the state hashes differ from the reference
host's, as they must when any last digit does). That is what the mapping of section 8 is for.
The feedforward asks for exactly the force the order's acceleration needs, the drone has
four to seven times the authority asked of it, and no jet passed 24 % throttle. It is also
the limit of the evidence: the body is exactly the one jetselect is told about, thrust
follows the command within the tick, and there is no noise or delay. "Tracking error" in
the reference host's summary line (0.138 m, 0.140 m in the crossing) is the distance at
which a Hold takes over from the approach, as on the reference host; the error against the
reference motion of Velocity orders is the 2.3e-13 m of the table.

Diagnostic flights, not acceptance runs (`--thrust-factor`, `--true-mass-factor`; the runner
says so on its second line), flown to see the tracking and saturation paths do something.
Each is `--crossing --shift auto`; the ranges are over its two or three runs. Re-flown on
the merged code; the outcomes (which pass, which fail and why) are those of the first
flights, the figures moved. The last row alone was flown again with the route round taken
berths (4.3).

| Drone | Result | Last arrival | Smallest gap, to intruder | Realised peak | Saturated ticks | Library statuses other than `Valid` |
|---|---|---|---|---|---|---|
| mass x 0.95, jetselect told 4500 kg | PASS | 54.900 s | 3.105 m, 4.073 m | 1.8947 m/s² | 0 | none |
| mass x 1.1 | PASS | 54.883 s | 3.142 m, 4.677 m | 1.6779 m/s² | 0 | none |
| mass x 1.25 | PASS | 54.967 s | 3.157 m, 4.910 m | 1.5212 m/s² | 0 | none |
| mass x 1.6 | PASS | 58.717 s, 55.283 s, 55.267 s | 3.146 m, 4.618 m | 1.2456 m/s² | 0 | `Waiting` 964 to 1,544 agent-ticks |
| mass x 0.85 | **FAIL** `[limits]` | 54.950 s | 3.120 m, 4.617 m | 2.1176 m/s² | 0 | none |
| thrust caps x 0.2 (1.50 to 2.62 m/s² along the axes) | PASS | 55.300 s | 3.030 m, 4.461 m | 1.8000 m/s² | 102 to 108 | `LimitedAuthority` 21 to 22, `UnavoidableConflict` 109 to 114 |
| thrust caps x 0.15 (1.13 to 1.97 m/s²) | PASS | 59.467 s, 58.467 s, 59.400 s | 2.969 m, 4.487 m | 1.8000 m/s² | 375 to 399 | `LimitedAuthority` 95 to 100, `UnavoidableConflict` 155 to 174 |
| thrust caps x 0.1 (0.75 to 1.31 m/s²) | **FAIL** `[arrival]` | 28 of 30 by 90 s in all three (the other two within 0.31 m, settling) | 3.055 m, 3.637 m | 1.7006 m/s² | 4,457 to 4,662 | `LimitedAuthority` 1,211 to 1,252, `UnavoidableConflict` 1,632 to 1,701, `Waiting` 12 to 41 |

The two weakest rows were flown again at the end of the review fixes and are as they fly now
(the others were re-flown too and had not moved). Before the fixes that followed the first
re-measurement they read: x 0.15, last arrival 59.100 s to 60.117 s, 3.132 m, 372 to 447
saturated ticks, `UnavoidableConflict` 183 to 264; x 0.1, 28, 28 and 26 of 30, 2.244 m, 4,812
to 4,905 saturated ticks, `UnavoidableConflict` 1,629 to 1,717.

- *A wrong mass* is not seen as tracking error (at most 3.7e-4 m and 0.031 m/s in these
  flights), because every order re-bases the reference on the realised velocity. It is
  seen as a realised acceleration of the asked one divided by the mass factor, which the
  achieved-acceleration feedback carries. jetselect's own velocity loop removes little of
  it in the 50 ms an order lasts.
- *A body lighter than jetselect is told* breaks the scene's acceleration limit: 1.8 m/s²
  asked is 2.1176 m/s² realised at mass x 0.85, on every agent from the first tick, and the
  checker says so. The pilot shapes what it asks, not what the body does; the margin
  between `acceleration_cap` (1.8) and the scene's 2 covers a body 5 % lighter (1.8947 m/s²
  flown; 10 % by arithmetic), not 15 %. The library is told (achieved acceleration) but has
  no rule for a body that over-delivers, and nothing was changed to hide it.
- *At mass x 1.6* the realised acceleration is 62.5 % of the ordered one, just above the
  60 % at which section 4.11 reports `LimitedAuthority`, so the library goes on planning
  with authority the body does not have. Clearance holds (3.15 m), every agent arrives by
  the scene's rule (within 1 m below 0.15 m/s for 2 s), but the approach to the berths is
  slow and `Waiting`: in the two crossing runs the scene's rule ended the flight before a
  single Hold had been issued. In the nominal one of the first flights, traced, all 30
  agents were then 0.57 m to 0.71 m from their berths on Velocity orders, `Waiting` (the
  farthest three with reason "stalled"); the merged code was not traced again.
- *Weak jets* are reported: the pilot's own shortfall test counts 102 to 4,662 saturated
  ticks, the library answers with `LimitedAuthority`, and the school still arrives with
  clearance down to thrust x 0.15. At x 0.1 `Ability` promises 2 m/s² to a body that has
  0.75 to 1.31; in all three runs 28 of 30 have completed their hold when the run ends at
  90 s and the rearmost two (123, 124) are 0.12 m to 0.31 m from their berths, still
  settling, with no clearance failure (3.055 m). (Before the route round taken berths of
  4.3: in the baseline and the nominal crossing agent 104 was at rest 19.3 m from its berth
  at 90 s, `Waiting` with reason "stalled" since 80.6 s, and in the shifted crossing all 30
  were in at 89.150 s, smallest gap 2.02 m.) (As first re-flown: agents 124 and 130 still moving 6.3 m and 1.3 m
  out, and four agents 0.11 m to 0.17 m out in the shifted crossing.) Assumption 3 of section 5 (a truthful `Ability`) is what the three
  weak-jet rows violate, by design.
- *A derating is now also said to the neighbours.* The three weak-jet rows are from the
  library with the plan in Memory limited to the brake the body is believed to have
  (section 4.11). Before that, a derated agent kept the brake-out of its last plan at the
  brake it had been certified with, the school went on as if nothing had happened, and
  these flights showed no `UnavoidableConflict` at x 0.2 and x 0.15 (21 agent-ticks at
  x 0.1). Now the tick that derates an agent at cruise in the school lengthens its
  brake-out by a quarter, the stop of the agent 6 m behind or ahead is no longer clear of
  it, and both report `UnavoidableConflict` / `InvariantLost` with `host_assist` until the
  spacing has opened, typically five ticks: 109 to 114 agent-ticks at x 0.2, where the
  smallest gap of the flight is 3.03 m. That is the invariant doing what it says for a
  body that is weaker than its `Ability`; it is also a quarter of a second of alarm for a
  flight that came to no harm. The pilots were asked for less than they had reported not
  to have: saturated ticks at x 0.15 fell from 1,734 to 2,079 to 372 to 447 (375 to
  399 now), and the last arrival from 64.0 s to 60.1 s (59.5 s now). At x 0.2 they rose from 81 to 102 to 108 and the last
  arrival moved from 55.08 s to 55.30 s.
- jetselect's `Status::Saturated` alone would have reported 19 to 21 of the 102 to 108
  saturated ticks at thrust x 0.2 (section 8).

Not done through JetSelect: A02 to A05; a Hold on a moving frame; disturbances, thrust lag,
sensor noise or command latency; `estimate_stop()` as stopping-distance feedback.

**Acceptance A02 to A05.** Flown on the reference host with GCC 13 (Release); every number
is from the realised 60 Hz trajectories, clearance from the independent chord sweep. Each
case is `flightweave_school --case <name>` and a ctest of the label `acceptance`.

*Core changes these flights forced.* (1) The progress measure of 4.9: path to go instead of
distance. Found in A04 (agent 203, recalled while flying away at 10 m/s, was `Waiting` from
2.05 s after the recall for 9.6 s; 204 to 206 for 8.0 s each from 2.35 s after the target's
velocity step) and in the A03 unavoidable scene left to run (both agents `Waiting` 13.0 s
and `Blocked` 2.45 s and 1.30 s on the way back to finishes they had overshot; the case's
assertion on that fails with the old measure). After
the change: no `Waiting` and no `Blocked` tick in either, and the A01 hashes are unchanged
(`0f2ac60d42fd12a9` baseline, `71a8370601975698` crossing) because A01 never stalls.
(2) A `Waiting` order names a goal inside a keep-out or a blocked route as its reason at
once (4.9). Nothing else in the core changed.

*A02, agent 107 at 0.5 m/s², 150 s deadline.* Four flights: A01 and A02, each without and
with the crossing (nominal schedule; swept through the A02 baseline it comes to −1.048 m of
agent 106 at 33.6 s, so the school has to avoid it), and a fifth with the intruder's
schedule moved by 32.400 s to be abeam of agent 107.

| Agent 107 | full ability (A01) | limited (A02) |
|---|---|---|
| Selected cruise speed, largest | 13.300 m/s | 7.746 m/s |
| Realised peak / mean moving speed | 13.226 / 9.760 m/s | 7.745 / 5.304 m/s |
| Realised peak acceleration | 1.800 m/s² | 0.450 m/s² |
| Last at 98 % of its peak speed | 35.6 s, 87.2 m from its berth | 62.75 s, 95.7 m from its berth |
| Arrival (hold complete) | 53.967 s | 101.117 s |
| Latest arrival of the other 29 | 54.883 s | 56.183 s |
| Furthest behind the school's median distance to go | 0 m | 225.6 m |
| Path length | 506.4 m | 523.9 m |
| Its smallest swept gap | 3.264 m (agent 113) | 3.188 m (agent 101, t = 5.1 s) |

School minimum swept gap 3.106 m (agents 106 and 112, 23.75 s) and 4.241 m to the obstacle
in every A02 flight; 4.746 m to the intruder (agent 111) in the crossing; all 60,690 orders
of each flight `Valid`; no tier 3 or 4 decision; no agent that had arrived moved more than
0.053 m from its berth afterwards; state hashes `a6c28d96337c2e9c` (baseline) and
`6ab3aecfadcb0aa6` (crossing). The prediction of section 10 was 93 s; it took 97.9 s flying past the parked 101 and takes
101.1 s since it is led round the taken berths and up into its own from below (4.3). Baseline
and crossing give agent 107 the same path to the millimetre: by the time it reaches the
intruder's track the intruder is long gone. With the schedule moved to meet it the intruder
passes 19.031 m from agent 107, which is where its track lies from that agent's path, and
the agent does not have to deviate. **The fixture's crossing therefore tests the school
with a weak member in it, not the weak member's own avoidance of the vessel**; the track
was not moved to make it one. The other 29 arrive 1.3 s later than in A01 (101, the berth
neighbour 107 has to go round, is the last of them).

*A03.* Limits as assumed in section 10 (14 m/s, 2 m/s², radius 3.3 m).

| Scene | min swept gap | at | arrived (both, or the one controlled) | state hash |
|---|---|---|---|---|
| Head-on along X | 4.521 m | 9.23 s | 27.767 s | `3765529b0e41c267` |
| Second body ballistic | 4.681 m | 9.65 s | 27.900 s | `bcb1a4ff7e9d955d` |
| Permuted, along Z (vertical) | 4.531 m | 9.28 s | 27.867 s | `7974cb3eb259d657` |
| Permuted, along Y | 4.534 m | 9.28 s | 27.867 s | `24a316b4c05b2ba1` |
| Along Z, ballistic | 4.681 m | 9.65 s | 27.900 s | `fc11c4b1b0764fc3` |
| Along Y, ballistic | 4.681 m | 9.65 s | 27.900 s | `02837fe2e7c99740` |

An agent alone flies the leg in 27.767 s, so the encounter costs 0.13 s at most. Every scene
is flown twice and once with the input arrays shuffled every tick: state hashes at every
physics tick and each agent's commands at every coordination tick are identical. How the
symmetry breaks, as measured: agent 1 is ordered sideways first, at 1.25 s (tick 25,
lateral acceleration (0, 0.775, −0.458) m/s²), agent 2 at 1.80 s; the centres pass 11.12 m
apart; the two paths are not point-symmetric (largest |p1 + p2| 2.1 m). With the two ids
exchanged, agent 1, now starting on the other side, again moves first with the same
lateral acceleration: the choice belongs to the id (decision order, and a lateral axis
that is a function of seed and id), not to the place. What follows is not the mirror image
(13.9 m apart at the most), and the permuted scenes are not mirror images of the first
either, as section 10 expected; the ballistic ones are exact permutations of each other
(same gap, same times). Unavoidable, ±5 m: both agents report `UnavoidableConflict` /
`InvariantLost` on coordination tick 0 with a `Velocity` order of 1.800 m/s² (the cap),
sideways, time to violation 0.100 s, `host_assist`; the surfaces overlap by 5.922 m at
0.62 s, reported and excluded from the collision-free metric, as the brief says. Left to run for 60 s the conflict is reported on 46
agent-ticks and never again, nobody is `Waiting` or `Blocked`, and both hold their
finishes from 16.9 s (18.1 s and 18.4 s before a gap that is already lost was ranked as in
section 4.7: while the two flew apart still overlapping, the coast won on the sweep's
rounding, and now the preferred manoeuvre, which already brakes for the finish, does).

*A04.* The brief gives no numbers, so the mission is this host's (`a04_mission()`): a
leader vessel (contact 900, 8 m radius, 6 m/s along X) with six escorts on stations 30 m out
on each axis; a target vessel (contact 901, 6 m radius) under way 216 m off at (5, 1, 0) m/s;
at 5 s escorts 203 to 206 are assigned to stations 28 m round the target; at 20 s agents
202 and 203 are exchanged in one tick (202 leaves the leader for the target, 203, in
mid-flight at 10 m/s, the reverse); at 45 s the target's velocity steps to (7.5, −1, 0.8) m/s;
at 65 s the four with the target are recalled to the leader, by then 390 m further on; and
a School of six (301 to 306) flies from rest 600 m along −X on a line through the leader's
formation. 120 s, 12 agents, 2,400 coordination ticks, none rejected.

| | measured |
|---|---|
| Orders | 28,800 for 12 agents × 2,400 ticks: one each, ids ascending, the group the snapshot gave |
| Membership | 10 changes, each reported as one `Moved` at its tick; the exchange at tick 400 as two; agents the change did not touch keep their `Hold` |
| Min swept gap | 3.204 m (303 and 305, same group); 4.766 m between groups (201 and 204); 5.515 m escort to second swarm (202 and 302, 27.9 s); 4.687 m to a vessel (301 and 900) |
| The crossing is real | flown apart, escorts and second swarm come to −3.819 m (201 and 305, 29.7 s) |
| Cross-group visibility | an agent of another group named as limiter on 485 agent-ticks, both ways |
| No pose jump | largest step 0.2544 m at a peak of 15.262 m/s; peak acceleration 1.800 m/s² |
| Target velocity step (3.3 m/s) | three agents on station pushed 6.84 m off at most, all back after 11.4 s; pilots saturated for 45 agent physics ticks, `LimitedAuthority` on 15 agent-ticks |
| Arrival | 12 of 12 on their final stations, the last (an escort recalled at 65 s) at 99.4 s |
| Moving home | all six on station at the end (errors below 1e-4 m), at 6.000 m/s in the reference frame, `Hold` anchored to contact 900 with target and rest velocity the leader's |
| Status | 28,785 `Valid`, 15 `LimitedAuthority`; no `Waiting`, `Blocked` or conflict |
| Deterministic | flown twice, and with agents, groups and contacts shuffled every tick: commands and Memory hash identical on all 2,400 ticks (Memory `0dc866a2ff58866c`) |

Notes. `Ability::max_speed` is a cap relative to the rest velocity (`snapshot.h`): the
15.26 m/s in the reference frame is agent 202 on its way to a target that is itself under
way, and relative to its own group's frame no agent exceeds 13.237 m/s (cap 13.3; the
mission evaluation asserts the Ability's 14).
A vessel cannot step its velocity by 3.3 m/s; the step is the harshest form of "change the
target velocity", and the cost above (stations lost for 11 s, with the pilots truthfully
reporting saturation) is what it does. The vessels are `Obstacle`-kind contacts, whose
motion the library may take as certain. Not flown: a `Traffic`-kind or agent leader, a
rotating frame, slotless escorts, a track without a body.

*A05*, on the A01 baseline (3,294 physics ticks, 1,098 coordination ticks, hash
`acd1107ecd7b83ab`).

| Check | Result |
|---|---|
| Save at 12 s, restore into a second host | 2,574 physics ticks and 859 coordination ticks compared: state hashes and each agent's command identical; final hash equal to the reference run's. A failure prints the first divergent tick (and agent); the summary has a `replay` line |
| Arrays shuffled every tick | identical over all ticks |
| Render loop at 24, 60, 144 Hz | identical over all ticks |
| Origin moved by (1e5, −2e5, 3e4) m | 2.517e-8 m (whole run) and 2.831e-8 m (`rebase()` at 12 s) between relative paths; tolerance 1e-6 m; both runs pass A01's assertions |
| Rejected, Memory hash unchanged, no orders | duplicate ids; dt zero, negative, NaN, changed; NaN position, infinite velocity, NaN in a contact, NaN in the frame; a frame revision never rebased to |
| Rejected with `required` filled, `next == previous`, output untouched | workspace bound for 8 of 30 agents; workspace unbound; 29 output slots for 30 agents |
| Committed, 30 finite orders | an empty group added (every order equal to the undamaged snapshot's); unknown group (that agent `MissingTarget`, `Coast`); track invalid (all 30 `MissingTarget`, none told to hold); coincident centres (both `UnavoidableConflict`, `host_assist`); no agents at all (0 orders) |
| After ten rejected snapshots at 12 s | the flight ends with the reference hash, all 3,294 ticks identical |
| Three NaN snapshots in a row in flight | three ticks rejected, the orders in force carry the school; arrives, 3.276 m |
| Track invalid for 2 s in flight | 1,200 `MissingTarget` agent-ticks, every agent 24.9 m or more nearer its berth afterwards, 3.157 m, 30 of 30 arrive by 54.883 s |
| A single drone | arrives and holds |

Coincident centres get a `Coast` with zero acceleration: bounded and finite, but no
direction separates two bodies at one point, so the order does not try; the host is asked.
"No silently dropped neighbour" is shown as capacity never truncating (the tick is rejected
with what would suffice) and every committed tick ordering every agent; the core has no
neighbour cap to drop from (risk 2 is its price).

**Triage of what the three integrations reported about the core.** Each item was
reproduced on the merged code before it was judged.

| Reported by | Item | Verdict |
|---|---|---|
| Benchmark | A `Blocked` or `Waiting` order that names no limiter (crowded-256: "first Blocked order: agent 1087 ... limited by nothing") | **Bug, fixed.** The diagnosis named only what the chosen manoeuvre meets, and a stalled agent standing still meets nothing; the stall ladder then had nothing to sidestep or flip against. A stalled order now names what its preference ran into (4.9, `orders.h`; test `[orders]` "a stalled agent that meets nothing itself names what its preference ran into", 18 assertions fail without the change). Re-flown: no stalled order without a limiter in crowded-86, -130 and -256 |
| Unreal boundary | The core does not compile as one translation unit (UnrealBuildTool's default) | **Bug, fixed.** Three helper names were defined in two unnamed namespaces each. Defined once now; `flightweave_unity_check` compiles the merged core under the strict flags with both compilers |
| Unreal boundary | Two tests keep a `Memory` (a quarter megabyte) on the stack | **Fixed** (tests only). Largest test frame now 3 kB |
| Unreal boundary | A core test fails on wall time (0.7 s for about 35,000 sweeps) | **Fixed** (test only). 0.30 s was measured in a sanitised Debug build; the ceiling is 20 s, a guard against a refinement that runs away, and the time is still printed |
| Benchmark | A late School member strands itself inside its own formation (86 agents and more) | **Real; answered after integration, not closed: risk 21.** A liveness failure with clearance kept. What it needed was a route round occupied berths (4.3) and a stand-off (4.9). Over eight shifts at 86, 88, 120, 200 and 256 agents every agent arrives in 38 of 40 flights (4 of 40 before). What still strands is shut in between held berths, says so, and the host's exchange of berths, flown, brings it home |
| Benchmark | The 2 ms p95 target is missed at 84 agents; cost grows with n² even when nothing interacts | **Real, not a defect of behaviour: risk 2.** A provisional target, missed and reported. Since the speed-up (4.7, "Certainly clear") it is met in the sparse scene and still missed in the crowded one ([benchmark.md](benchmark.md)) |
| JetSelect example | A body that realises 62.5 % of the ordered acceleration (mass x 1.6) is not reported as `LimitedAuthority` | **As designed.** The threshold is 60 % (4.11) and the body is not the one `Ability` describes (assumption 3). Clearance held; the approach to the berths was slow and `Waiting`. Not changed: a threshold nearer 1 would trade this for false reports during ordinary transients, and it was not tuned on one diagnostic flight |
| JetSelect example | A body lighter than jetselect is told over-delivers and breaks the scene's acceleration limit (mass x 0.85) | **Not the library's to fix.** `step()` orders 1.8 m/s² and the body does 2.12; the pilot and the host own what the body realises. The library has no rule for over-delivery and none was added |
| JetSelect example | With thrust caps at a tenth, `Ability` promises what the body cannot do; two agents do not arrive | **Assumption 3 violated by construction.** Reported by the library as `LimitedAuthority`, and at the worst as `UnavoidableConflict`; clearance held |

**Cost.** `flightweave::step` for the 30-agent scene on the build machine (Intel Xeon at
2.3 GHz, one core), wall time per
coordination tick over the 1,098 ticks of a flight, measured again on the merged code with
the process pinned to one core: median 0.55 ms, p95 0.82 ms, p99 0.97 ms, largest 1.0 ms
in the baseline and 0.58 ms, 0.83 ms, 0.93 ms, 1.1 ms in the crossing (GCC 13; Clang 18:
0.46 ms, 0.72 ms, 0.83 ms in the baseline). Unpinned, beside other work, single ticks of
1.3 ms to 3.2 ms were seen. Median and p95 were 0.89 ms and 1.11 ms in the first flight;
nothing had been optimised by then, the scene is less contested. After the review fixes, pinned,
three runs each: 0.59 ms, 0.87 to 0.89 ms, 1.0 ms, 1.0 to 1.2 ms in the baseline and 0.62 ms,
0.87 to 0.88 ms, 0.97 ms, 1.1 ms in the crossing (GCC); 0.47 to 0.50 ms and 0.72 to 0.74 ms
in the baseline with Clang. **After the speed-up**, pinned, three runs each: median 0.17 to
0.18 ms, p95 0.26 ms, p99 0.27 to 0.29 ms, largest 0.33 to 0.45 ms in the baseline and 0.19 ms, 0.26 ms,
0.29 ms, 0.33 to 0.52 ms in the crossing (GCC); 0.19 ms and 0.25 ms in the baseline with Clang. The
runner prints these figures with every summary. They are under the provisional 2 ms p95 for this 30-agent scene; at 84 agents the
target is met when the agents hardly interact and missed when they cross
([benchmark.md](benchmark.md), risk 2).
