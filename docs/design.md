# flightweave design record

Release A: free flight and formation (A1 to A6, acceptance A01 to A05).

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
| NaN or infinity where a finite number is required; `dt <= 0`; `dt`, seed or frame revision differing from Memory; tick not after Memory's; Memory version mismatch; `previous` and `next` aliased; snapshot age negative or above `max_snapshot_age`; latency beyond `max_latency_ticks`; an entity id equal to `no_id`; duplicate id within a kind; non-unit quaternion; non-positive radius; proxy or route range outside its array; any Ability, Style, Config, agent, group, contact or waypoint field out of its documented range; any magnitude above 1e12 | **Rejected**, `TickStatus::InvalidInput` |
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
5. **Per agent**: execution feedback, planning limits, target, and the *remainder of its
   last plan* as a path (`path.h`); stall ladder.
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
| contingency brake *b* | `contingency_brake_fraction` · `max_braking` · *s* | 0.85 · 2 = 1.7 m/s² |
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
`Guidance::acceleration_cap` is the larger of the planning acceleration and the fallback
brake, so the expiry branch always fits under the cap a pilot enforces.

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
4. **Stall sidestep** (section 4.9), if the ladder has reached it.
5. **Corridor**: held inside the route corridor.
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
   An agent already inside ρ is steered along unit(**n̂** − *k* **ĉ**) with *k* growing from
   0 at the surface to 0.5 once the detour margin is used up, so grazing the sphere does
   not kick the heading.
7. **Cap** to the cruise speed relative to the rest velocity.

An agent with no goal, or with a stale or missing target, prefers exactly its present
velocity; none of the steps above is applied. The leg cap is never below the slot's own
speed relative to the rest velocity. On a route, the run to waypoint 0 starts where the
frame origin would be with the agent on station (Memory has no leg-start field), and its
corridor does not bind before waypoint 0. Reaching a waypoint counts as progress for the
stall ladder.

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
brake to the rest velocity, then the rest velocity for ever. The **intent path** is what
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
the comfort gap wherever it uses the value. Growing radii are refined like curvature. Over
an infinite interval, tails with relative speed below 1e-9 m/s are at relative rest (two
brake-outs to one rest velocity end equal only to rounding), and a radius sum that grows
for ever reports a lost gap, so uncertain movers are always given a finite horizon.
Tolerances below 1e-6 m are served at 1e-6 m.

Compound proxies are not used by the selection in release A: every body is its bounding
sphere (`Proxy::radius`). `sweep_compound` exists and is tested, but `World` carries no
proxy spheres to feed it.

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
  plan certified once still passes when it is swept again a tick later.
- **F (clean stop).** Its contingency against traffic, uncontrolled agents, moving
  obstacles and cooperating agents with a *different* rest velocity, until
  `traffic_dwell` after both have come to rest (at most `max_horizon`).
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
| Agent with no plan yet (fresh Memory, just appeared) | brake now to its rest velocity | the same |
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

Within tiers 0 to 2 candidates are ordered by: not passing a body on the wrong side inside
the comfort gap; then cost; then index. Costs within 1e-9 relative are equal.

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
against a 2 m/s² one. Shares only weight comfort. They never enter a check.

Within tiers 3 and 4 the order is: largest margin to the violated gap, then latest
violation, then lowest closing speed, then index. The order issued is still an attainable
acceleration within the cap: no impulse, no invented braking.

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
to rest is a contraction, so velocity differences do not grow while braking). One sweep of
that reference contingency showing more than `required + D` skips the body for I and F.
At cruise *D* is about 2.0 m, so school neighbours at 12 m (3.9 m of slack) are skipped
while flying in step. The analogous bound on intent velocities skips bodies for N; it is
a bound on intents without their stop, so it covers a candidate for a body only when the
pair's anticipation ends before that candidate's intent begins to brake for its target,
and the body is swept otherwise. The tests run selection with culling on and off and
require identical orders and Memory.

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

Each agent remembers its best distance to go. Without `progress_epsilon` of improvement
for: 2 s → `Waiting`; 4 s → a sidestep of 0.3 × cruise round whatever limits it is added to
the preference; 8 s → the passing or detour side is flipped, once, no sooner than 5 s after
a previous flip; 15 s → `Blocked`, `host_assist`, and the group reports `corridor_blocked`
or `needs_new_route`. An agent within `progress_epsilon` of its target is never stalled
(the last half metre of the arrival curve takes seconds); one that is holding, has no goal
or no valid target is not stalled either and forgets its best distance. The flip is retried
each tick until something can be flipped, once per stall; when the limiter is the detour
obstacle the detour normal and any latched side flip together. Pairwise deadlock was
expected not to occur (decisions are sequential and one party always sees the other's
choice). The first school flight had one, at the berths; its cause was intents that flew
on through their berths (sections 4.4 and 15), and with intents that stop the A01 flights
have no `Waiting` tick at all. Gridlock is detected and reported, not solved.

### 4.10 Arrival and holding (`arrival.h`)

Velocity orders are used all the way in: the arrival curve gives 0.36 m/s at 0.5 m and
0.1 m/s at 0.13 m. Inside the group's arrival tolerances (0.5 m, 0.1 m/s) the `hold`
candidate is offered: the agent is then certified as a ball of radius *r* + 0.75 m riding
its slot, and gets a `Hold` order naming its target point, offset, group and anchor. Two
holding school drones need 6.6 + 1.5 + 2 × 0.75 = 9.6 m between slots; the grid has 12 m.
A holding agent takes no share of anyone's avoidance and ignores cooperating agents'
intents, so late arrivals go round it; it still leaves its station for traffic. `arrived`
latches after `hold_time` (2 s) inside the tolerances, stays while the agent is inside or
still holding, and drops when it is neither; the group is `ready` when every guided member
has arrived. A remembered Hold plan counts as a ball on its slot only while the agent is
still holding on a target that resolves; after a new leg or a lost target it is flown out
from the realised state with the allowance kept in its radius.

### 4.11 Execution feedback (`planning_limits.h`)

On `PilotStatus::Saturated`, on an achieved acceleration below 60 % of what was ordered, or
on a realised position more than half the tracking tolerance from the planned one (the
last two are not judged for a Hold plan, whose pilot is allowed the wider hold allowance),
the remembered authority scale is multiplied by 0.8 (floor 0.25) and the agent reports
`LimitedAuthority`. After 1 s without such a tick it recovers by 2 % per tick. The scale
multiplies speed, acceleration and braking limits, so the agent asks for less, brakes
earlier and flies slower (through the leg cap).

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
4. Obstacles keep their stated velocity; proxies cover the hulls; attitude is roughly
   constant over a prediction for compound proxies.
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
  amplify that; the proposed tolerance is 1e-6 m on relative paths for shifts up to 1e5 m,
  and the test reports the first divergent tick instead of assuming none.
- **Memory.** A plain value: `Memory{}` is reset; copying is save and restore; `operator==`
  compares the header and the entries in use. `version` must match. It caches three kinds
  of frame-dependent data (planned position; rest, planned and intent velocities), which
  `rebase()` transforms together. Sizes at default capacity: 246,832 bytes (960 per agent).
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
| `spacing` | 12 | 12 | m, (0, 1e4] |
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
9.0e-17 degrees).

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
appears. Arrival times change by 0.23 s at most (agent 106). Schedules shifted by −3, −2,
−1, −0.5, +0.35, +0.7 (the runner's intercepting shift), +1.5 and +2.5 s pass with 4.1 m to
5.4 m to the intruder and the same last arrival (54.9 s).

Later schedules pass too, but not gracefully, and they show what risk 5 costs. Agent 106 is
the last of its file to cross the intruder's track. Delayed by 2.5 s or more the intruder is
still short of that file when 106 comes up to the track: flying on is predicted clear by a
wide margin (check N passes), but for part of the approach a brake-out would come to rest
on the track less than `traffic_dwell` before the intruder sweeps it, so every candidate
but `brake` fails check F (26 or 27 of them, tick after tick), and tier 0 is preferred to
tier 1. At +2.5 s 106 brakes for 2.1 s and flies on; at +3.2, +4, +5 and +6 s it brakes for
4.2 s to 7.6 s, to a stand at the edge of the track at +4 s and later, and lets the intruder
by at 1.88 m, 1.25 m (the planned minimum: 1.252 m), 1.83 m and 3.49 m. It then arrives at
59.5 s to 63.4 s, with up to 28 `Waiting` agent-ticks at +6 s. No other agent stops, every
status stays `Valid` or `Waiting`, and every one of these runs passes the acceptance
assertions; a stop beside a passing vessel when a 4 m sidestep would have cleared its track
is nevertheless not the behaviour the brief describes, and it is one schedule change away
from the accepted run.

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
109 and 113. This berth entry is an explicit regression test: 107 must arrive without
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
the same snapshot with another rest velocity: checks F and N both ways. Same-tick join and
leave is resolved in id order. Orders are accelerations from the realised state, so there
is no pose jump.

**A05.** Save and replay is a copy of `Memory`. Shuffles, render rates and origin shift are
covered in section 6; each bad input maps to a row of the table in section 2.

---

## 11. How the review concerns were resolved

| Concern | Resolution |
|---|---|
| Guarantee void when the rest velocity changes (A04) | Selection step 4: the old rest velocity stays certified until a brake-out to the new one passes; status `Waiting` / `RestTransition`, never a conflict for that reason alone. |
| Late arrival past a parked lane-mate; settled agents must not be displaced | Holding agents take no avoidance share and ignore cooperating intents; group-outward side rule; analytic tangent candidates; regression test named in section 10. |
| Far go-to and uncapped jetselect braking | No go-to in release A. Velocity orders to the berth, `Hold` only after arrival, executed by a capped pilot-side tracker. |
| Candidate chatter | `repeat` candidate, change-of-intent cost, coast hysteresis, tie band. The runner counts acceleration-direction reversals per agent. |
| Weak-agent cruise was a hard-coded length | Leg cap derived from the leg and the agent's own braking (`brake_leg_fraction`). |
| Crowded cost | Check order I, F, N with early exit; other bodies' paths built once per tick; result-neutral culls; lazy cut-off; `Result::candidates_evaluated` and `pair_checks` for the benchmark. No grid. |
| No snapshot freshness input | `Clock::snapshot_age`, `Frame::age`, `Contact::age` in seconds; whole-snapshot staleness rejects, a stale target is a per-group status. |
| Data-dependent rejection (pair pool, debug slots, config fingerprint) | None of the three exists. Capacity is counts only; debug truncates; Config may change. |
| `no_id = 0`; shared id space; input-index output | `no_id` is the maximum; separate spaces with an `Entity` tag; output in ascending id. |
| One missed tick stops the school | `order_grace_ticks` (default 1), certified as extra hold in every contingency. |
| Pass-latch overflow claimed harmless | Table of 8; eviction replaces the stalest entry and is counted in `Result::side_evictions`. |
| Style carried solver policy | `Style` is art direction only. Fractions, margins and horizons are `Config`. |
| Flying at the hard limits | Speed 0.95, acceleration 0.90, braking 0.85 of the limits; the runner asserts realised peaks. |
| First tick has no certified plan | An agent without a plan is treated as "brake now"; A03 and A04 start that way and must yield `Valid`, with `UnavoidableConflict` only in the ±5 m case. |
| Stopping in a crossing vessel's path | Check F and the tier 0 over tier 1 preference. |
| Validation must not share a bug with the library | The swept-clearance checker in `host/` is written independently of `sweep.cpp`. |

Two concerns are **not** solved by design and are carried as risks: the cost in a crowded
84-agent scene, and gridlock among three or more agents.

---

## 12. Known risks

1. **A01 passes on one scene, one seed, one host.** Section 15 has the runs. The other
   acceptance runs of the runner (A02 weak member, the A03 built-ins, A05 replay and
   shuffle) exit 0 on the same build, but nobody has read their traces the way A01's were
   read, and A04 has not been run. The fixes that made A01 pass were found on this scene;
   they are general (none reads an id, a position or a scene constant), but they have only
   been flown here.
2. **Cost when crowded.** One reference sweep per body per agent per tick is 7,500 sweeps
   for 84 agents before any candidate is evaluated. The provisional 2 ms p95 is at risk in
   crowded scenes; the levers are a cheaper far-field cull, fewer direction candidates, and
   only then a spatial index. Benchmark first.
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
5. **Timid near crossing traffic.** Preferring a clean stop makes agents slow down before a
   crossing vessel's lane more often than strictly needed, and one that cannot stop cleanly
   flies through on prediction alone (tier 1). Measured (section 9): with the A01 intruder
   2.5 s to 6 s late, agent 106 brakes, from +4 s on to a stand 1.25 m from the intruder's
   swept track, although its own crossing was predicted clear by seconds. `brake` is
   tier 0 for as long as it stops short. A tangent candidate is built round the vessel, but
   it turns the intent: the brake-out after its first tick still ends on the track, so it
   is tier 1 like the rest, and nothing ranks a tier 1 candidate that is on its way off the
   track above stopping. (Check F reaches `traffic_dwell`, 4 s, past the agent's own
   brake-out, so a vessel that sweeps the stopping place later than that does not count.) The
   nominal schedule does not trigger it: there the agents that meet the intruder are turned
   by check N early enough that their brake-outs clear it too.
6. **Brake-to-rest is conservative in columns** behind a weaker agent: the follower is held
   to the pace its own brake-out allows until it overtakes.
7. **Moving and rotating frames.** Agents of groups with different rest velocities are only
   predicted over a finite horizon. A hard-turning leader, or a fast-spinning formation
   frame, erodes the guarantee for its own escorts (assumption 6).
8. **Hold on a jetselect pilot.** The capped tracker now exists (`examples/jetselect/`) and
   was measured in A01: 0.138 m from the point to keep at most, 0.28 position tolerances
   against the 1.5 the hold allowance certifies. That is with a perfectly known body. With
   the body 60 % heavier than jetselect is told it was 0.26 m, with thrust caps at a tenth
   0.33 m (section 15); neither is a disturbance model, and a Hold on a moving or rotating
   frame (A03, A04) has not been flown through jetselect.
9. **Response time is modelled crudely**, as extra hold before the expiry brake. A pilot
   with a slow thrust response also lags inside the commit; that part is left to the
   tracking tolerance and the authority feedback.
10. **Escort stations from bearings.** Two slotless escorts whose bearings are closer than
    the hard spacing cannot both settle; the group never reports ready. Supply slots.
11. **Detours are one sphere at a time.** Clustered obstacles report `needs_new_route`
    early. That is the stated limit of A6.
12. **Compound proxies on spinning bodies** fall back to the bounding sphere. Conservative;
    it may block approaches release B needs.
13. **Whole-tick rejection** for one bad track stalls guidance for everyone until orders
    expire. Per-entity quarantine is possible later without an API change (it would turn a
    rejection into a per-agent status).
14. **Memory is a quarter megabyte** at default capacity and must not sit on a small stack.
    Every translation unit must agree on the capacity macros; the CMake target exports them.
15. **MSVC has not been built.** The flags mirror jetselect's (`/W4 /WX /permissive- /GR-
    /fp:precise`, `_HAS_EXCEPTIONS=0`), but only GCC 13 and Clang 18 have compiled the code.
16. **Braking stronger than acceleration.** `attainable_acceleration` allows up to
    `max_braking` against any non-zero heading, however slow. An agent with
    `max_braking > max_acceleration` could be clamped with it through rest for a whole
    period. The fixtures have equal limits; callers do not yet zero the heading below
    about *a* · dt.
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

---

## 13. Left for releases B and C

Not implemented, and no function is declared for them. What release A reserves so that B
and C are additive:

| Hook | Where | For |
|---|---|---|
| `OrderKind::Approach` | `status.h` | B: go to a moving control point with an orientation |
| `Phase::Staging`, `Align`, `FinalApproach`, `ReadyToLatch` | `status.h` | B: approach progression |
| `Guidance::has_orientation`, `orientation`, `control_point`, `target_offset`, `anchor_*` | `guidance.h` | B: shoe-to-socket alignment and holds relative to a socket |
| `FlightState::Excluded` | `snapshot.h` | B: locked drones stop receiving guidance and live in their owner's proxy |
| `Frame` with orientation and angular velocity; `point_position`, `point_velocity` | `snapshot.h`, `math.h` | B: p + R r and v + ω × R r for sockets (B01) |
| `GroupReport::unmatched` | `report.h` | B: unmatched members |
| `Snapshot` (sockets to be appended) | `snapshot.h` | B: `assign(candidates, sockets, policy, workspace)` in its own header |
| `Workspace`, `Limits` | `workspace.h` | B: scratch for `assign()` (a new field in `Limits`) |
| `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE`, pinned revision, `FLIGHTWEAVE_JETSELECT_SOURCE_DIR` | `CMakeLists.txt` | A: `examples/jetselect/` (section 8). C: the adapter is a separate target `flightweave_assembly` linking `jetselect::jetselect`; the core never does |

Deliberately out of A: sockets and assignment, approach axes and corridors with occupancy,
a rotating-frame approach constraint, contact right-of-way headway (every contact already
has absolute right of way), per-entity quarantine, a spatial index, cross-version Memory
migration, the Unreal wrapper.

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
| sides | `sides.cpp` | hashing |
| arrival | `arrival.cpp` | — |
| route | `route.cpp` | — |
| flock | `flock.cpp` | hashing |
| detour | `detour.cpp` | route, hashing |
| preferred | `preferred.cpp` | arrival, route, flock, detour, progress, hashing |
| candidates | `candidates.cpp` | limits, path (in-flight schedule), detour (tangent), hashing |
| select | `select.cpp` | candidates, path, sweep, sides |
| progress | `progress.cpp` | sides, arrival |
| orders | `orders.cpp` | path, arrival |
| diagnostics | `diagnostics.cpp` | limits |
| pilot | `pilot.cpp` | hashing |
| step | `step.cpp` | everything |

No stub is left (`grep -rn FLIGHTWEAVE_STUB core/src` is empty). Tests may include
internal headers (`core/src` on the include path), as jetselect's do; that is why the
planning-limits header is not called `limits.h`, which would hide the C header of that name.

**Build.**

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build

Options: `FLIGHTWEAVE_BUILD_TESTS`, `FLIGHTWEAVE_BUILD_EXAMPLES` (on when top level),
`FLIGHTWEAVE_BUILD_BENCHMARKS`, `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE` (off),
`FLIGHTWEAVE_CHECK_HEADERS` (every public and internal header compiled on its own under the
strict flags), `FLIGHTWEAVE_MAX_AGENTS`, `FLIGHTWEAVE_MAX_GROUPS`. `tests/`, `examples/` and
`tools/` are picked up when they exist. `host/` is the reference host (scenario loader,
acceleration-limited simulator, reference pilot, independent clearance checker, acceptance
evaluation); `examples/school.cpp` builds `flightweave_school`, and
its A01 runs (baseline, and crossing with `--shift auto`) are registered with ctest under
the label `acceptance`; `FLIGHTWEAVE_REGISTER_ACCEPTANCE` adds the A02, A03 and A05 runs
(off by default: they exit 0, but have not been reviewed as A01 has; risk 1).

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
| `Guidance::acceleration_cap` = max(planning acceleration, fallback brake) | `guidance.h`, 4.1 |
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
| Selection uses bounding spheres only; compound proxies are not consulted | 4.5 |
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

Not changed although raised: no leg-start field was added to `AgentMemory` (risk 17); the
default `max_snapshot_age` stays 0.25 s (section 2 says when it binds); `attainable_acceleration`
is as specified (risk 16).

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
5. As accepted below.

Two defects of the first flight were not traced to a line and are recorded as such: the
tracking error above the 0.25 m tolerance (0.39 m, then 0.31 m and 0.50 m in flights 2 and
3, on agents that were changing candidate every tick near their berths) is 0.138 m since
flight 4, and agent 124's `Blocked` with no limiter named has not occurred since flight 2.
Neither has a test that would catch its return other than the acceptance runs.

**A01 as accepted** (flight 5; `ctest -L acceptance`, plots from `tools/plot_trace.py`).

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
- *The first three ticks are not clean.* With a fresh Memory a body that has not decided yet
  counts as braking to rest (section 4.7), so on tick 0 every row but the front one sees a
  leader standing 12 m ahead and 15 agents start on a full-acceleration axis or corner
  candidate; 9 still do on tick 1 and 4 on tick 2, and from tick 3 all 30 fly `preferred`.
  That puts up to 0.15 m/s sideways (agent 101: 0.14 m/s at 0.1 s), and it goes slowly,
  because the preferred acceleration is spent on the forward deficit until cruise is
  reached: half is left at 3 s, by when agent 101 has drifted 0.31 m to the side. It does
  not show in the wide view. Giving an undecided body its
  preference as its intent in check N would remove it; that changes a frozen rule that A03
  and A04 start from and was left.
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
`jetselect::Memory`; `jetselect::step` runs once per body per 60 Hz tick (98,820 calls a
flight) and the nozzle forces it returns are integrated once (section 8). The scene's
14 m/s and 2 m/s² stay what the library plans with; the drone could do 7.5 to 13 m/s².
Registered as `acceptance.a01_school_jetselect_baseline` and `..._crossing` (`--crossing
--shift auto`). GCC 13 and Clang 18 Release print the same figures and hashes, and an
address- and undefined-behaviour-sanitised Debug build flies the baseline to the same hash.

| Quantity | Baseline | Crossing, nominal schedule | Required |
|---|---|---|---|
| Result | PASS | PASS | |
| Arrived, last arrival | 30 of 30, 54.900 s | 30 of 30, 54.900 s | 30 by 90 s |
| Smallest swept gap | 3.182 m (106 vs 112, 23.723 s) | 3.182 m (106 vs 112, 23.727 s) | 1.000 m |
| To the obstacle | 4.268 m (112) | 4.268 m (112) | 1.000 m |
| To the intruder | none | 4.721 m (111, 33.121 s) | 1.000 m |
| Peak speed | 13.3000 m/s | 13.3000 m/s | 14 m/s |
| Peak acceleration, realised | 1.800000 m/s² | 1.800000 m/s² | 2 m/s² |
| Asked of jetselect at most | 1.800000 m/s² | 1.800000 m/s² | |
| Saturation: thrusters, pilot limiter | 0, 0 agent physics ticks | 0, 0 | recorded |
| jetselect status | ok 98,820; all others 0 | ok 98,820; all others 0 | |
| Tracking, from the reference motion | 2.274e-13 m | 2.274e-13 m | 0.25 m tolerance |
| Velocity, from the setpoint | 5.503e-15 m/s | 5.503e-15 m/s | |
| Station keeping (Hold) | 0.1377 m, 0.275 position tolerances | 0.1379 m, 0.276 | 1.5 certified |
| Attitude, from the one to keep | 9.035e-17 degrees | 9.035e-17 degrees | runner fails above 1 degree |
| Main engine | 0 N | 0 N | runner fails above 0 |
| Trim jets, largest throttle | 0.2338 | 0.2392 | |
| Impulse, propellant, all bodies | 5.082e+06 N s, 1209.92 kg | 5.088e+06 N s, 1211.40 kg | |
| `Blocked`, `Waiting`, assist | 0, 0, 0 | 0, 0, 0 | |
| Status counts | valid 32,940 | valid 32,940 | |
| State hash | `b122aa4a3ca87925` | `38002d21c670b597` | |

The nominal intruder would have hit the JetSelect baseline (gap -0.750 m at agent 106), so
the nominal crossing run is the avoidance run and no shifted run is added.

What it shows, and what it does not. The JetSelect flight is the reference-host flight:
positions differ from the point-mass run by 6.6e-11 m at most over the whole flight (the
state hashes differ from flight 5's, as they must when any last digit does). That is what the mapping of section 8 is for.
The feedforward asks for exactly the force the order's acceleration needs, the drone has
four to seven times the authority asked of it, and no jet passed 24 % throttle. It is also
the limit of the evidence: the body is exactly the one jetselect is told about, thrust
follows the command within the tick, and there is no noise or delay. "Tracking error" in
the reference host's summary line (0.138 m) is the distance at which a Hold takes over
from the approach, as on the reference host; the error against the reference motion of
Velocity orders is the 2.3e-13 m of the table.

Diagnostic flights, not acceptance runs (`--thrust-factor`, `--true-mass-factor`; the runner
says so on its second line), flown to see the tracking and saturation paths do something.
Each is `--crossing --shift auto`; the ranges are over its two or three runs.

| Drone | Result | Last arrival | Smallest gap, to intruder | Realised peak | Saturated ticks | Library statuses other than `Valid` |
|---|---|---|---|---|---|---|
| mass x 0.95, jetselect told 4500 kg | PASS | 54.917 s | 3.191 m, 4.587 m | 1.8947 m/s² | 0 | none |
| mass x 1.1 | PASS | 54.883 s | 3.172 m, 4.688 m | 1.6779 m/s² | 0 | none |
| mass x 1.25 | PASS | 54.950 s | 3.203 m, 4.517 m | 1.5212 m/s² | 0 | none |
| mass x 1.6 | PASS | 60.267 s, 55.267 s | 3.170 m, 4.619 m | 1.2456 m/s² | 0 | `Waiting` 949 to 1,579 agent-ticks |
| mass x 0.85 | **FAIL** `[limits]` | 54.967 s | 3.261 m, 4.378 m | 2.1176 m/s² | 0 | none |
| thrust caps x 0.2 (1.50 to 2.62 m/s² along the axes) | PASS | 55.267 s to 55.283 s | 3.136 m, 4.281 m | 1.8000 m/s² | 99 to 105 | `LimitedAuthority` 33 to 35 |
| thrust caps x 0.15 (1.13 to 1.97 m/s²) | PASS | 57.067 s to 59.083 s | 2.923 m, 4.254 m | 1.8000 m/s² | 639 to 1,197 | `LimitedAuthority` 213 to 399, `UnavoidableConflict` 1 |
| thrust caps x 0.1 (0.75 to 1.31 m/s²) | **FAIL** `[arrival]` | 28 of 30 by 90 s | 2.930 m, 3.834 m | 1.7298 m/s² | 11,531 to 11,642 | `LimitedAuthority` 3,844 to 3,881, `Waiting` 488 to 602, `Blocked` 3 to 8 |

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
  with authority the body does not have. Clearance holds (3.17 m), every agent arrives by
  the scene's rule (within 1 m below 0.15 m/s for 2 s), but the approach to the berths is
  slow and `Waiting`: in the two crossing runs the scene's rule ended the flight before a
  single Hold had been issued. In the nominal one, traced, all 30 agents were then 0.57 m
  to 0.71 m from their berths on Velocity orders, `Waiting` (the farthest three with reason
  "stalled").
- *Weak jets* are reported: the pilot's own shortfall test counts 99 to 11,642 saturated
  ticks, the library answers with `LimitedAuthority`, and the school still arrives with
  clearance down to thrust x 0.15. At x 0.1 `Ability` promises 2 m/s² to a body that has
  0.75 to 1.31; two agents are still on their way at 90 s (agent 109 0.23 m from its berth,
  agent 118 2.4 m to 10 m), with no clearance failure (2.93 m). Assumption 3 of section 5
  (a truthful `Ability`) is what the three weak-jet rows violate, by design.
- jetselect's `Status::Saturated` alone would have reported 16 to 19 of the 99 to 105
  saturated ticks at thrust x 0.2 (section 8).

Not done through JetSelect: A02 to A05; a Hold on a moving frame; disturbances, thrust lag,
sensor noise or command latency; `estimate_stop()` as stopping-distance feedback.

**Cost.** `flightweave::step` for the 30-agent scene on the build machine (Intel Xeon at
2.3 GHz, one core), wall time per
coordination tick over the 1,098 ticks of a flight: median 0.54 ms, p95 0.85 ms, p99
0.97 ms, largest 1.9 ms to 2.1 ms from run to run (GCC 13; Clang 18: 0.45 ms, 0.72 ms,
0.82 ms). Median and p95 were 0.89 ms and 1.11 ms in the first flight; nothing was
optimised since, the scene is less contested. The runner prints these figures with every
summary. They are under the provisional 2 ms p95; risk 2 (crowded scenes) stands.
