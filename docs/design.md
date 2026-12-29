# flightweave design record

Release A: free flight and formation (A1 to A6, acceptance A01 to A05).

**Status of this document.** It describes what the code does. Every module is implemented
and `step()` runs the whole pipeline; where the implementation departed from the first
design the text below was changed, and section 15 lists those changes in one place together
with the result of the first flight of `fixtures/school.json`. The time, distance and cost
figures in sections 9 and 10 are still arithmetic from the brief and the fixture (a
kinematic model of the paths, not the solver): predictions, checked against realised
trajectories only as far as section 15 says. The jetselect figures in section 8 are quoted
from the measurements taken at revision `545b50dc` while preparing this design; they were
not repeated here.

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
acceleration, then hold. Both are exact for an acceleration-limited point mass, so the
reference host reproduces what was checked to rounding.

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
| 2 | repeat | last tick's | last tick's |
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
announced again every tick and never flown would pass check N for nothing. The orders
still in flight are defined once, by `in_flight_schedule` in `path.h`.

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
         + w_comfort Σ_j 2 share_j (max(0, comfort_j − gap_j)/comfort_margin)² / (1 + t_j/2)

with *u* the intent velocity, *c* the cruise speed and *acc_pref* the (attainable)
acceleration of the preferred candidate. Effort is measured from the preferred acceleration
and not from zero: measured from zero, coasting beats accelerating whenever the velocity
error is under about 22 % of cruise, and agents neither reach cruise nor brake for their
slots in time. `share` is this agent's part of the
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
while flying in step. The analogous bound on intent velocities skips bodies for N. The
tests run selection with culling on and off and require identical orders and Memory.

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
expected not to occur (decisions are sequential and one
party always sees the other's choice); the first school flight shows that it does, at the
berths (section 15). Gridlock is detected and reported, not solved.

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
| `cohesion` | 0.3 | 0 | [0, 1] |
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

---

## 8. Order kinds and jetselect

The core does not link jetselect. A pilot calls `reference(order, dt, seconds)` every
physics tick and feeds jetselect from it. Attitude is the host's (`Attitude::orientation(q)`
holds it fixed; excursion for this drone from zero spin: none).

| flightweave | jetselect command each physics tick | Notes |
|---|---|---|
| `None` | no `step` on the library's behalf | body is parked, locked or flown by someone else |
| `Coast` | `Translation::free()` | inertia preserved |
| `Velocity` | `Translation::match({.target = {.velocity = r.velocity, .acceleration = r.acceleration}})` | for this drone with a 2 m/s² ramp updated at 60 Hz: 0.000 m/s speed error, 2.000 m/s² peak |
| `Stop`, any expired order | the same `match`, on the expiry branch of `reference()` | never a `go_to` to the present position |
| `Hold` | `match` on `r.velocity` plus a position term toward `r.position`, limited by the pilot to `speed_cap` and `acceleration_cap`; `control_point` from the order | the pilot closes the position loop at 60 Hz against same-instant target data |
| `Approach` (B) | `go_to` with moving target, `control_point`, `max_speed`, plus `Attitude::orientation` | reserved; not issued in A |

Why not the obvious mappings: a `velocity` goal stepped to 14 m/s peaks at 13.1 m/s², a
`velocity` setpoint ramped at 20 Hz still peaks at 2.33 m/s² per physics tick, and `go_to`
plans its braking at 0.8 of real thruster authority (about 7.4 m/s² here). jetselect has
no acceleration limit, so the limit has to live in the reference the pilot follows. The
reference never changes faster than `acceleration_cap`, and it is re-based on the realised
velocity at every order, so error does not accumulate.

Feedback to return in `Agent::feedback`: `Saturated` when jetselect reports
`Status::Saturated` or `force_fraction < 1`; the achieved acceleration from
`report.achieved`; optionally `estimate_stop().distance`. The JetSelect run must record
tracking error against the 0.25 m tolerance before any safety figure is carried over from
the reference host.

`step` for jetselect must run at the physics rate (stepped at 20 Hz, a velocity step that
settles in 1.5 to 2.2 s takes 2.65 to 3.3 s), with one `jetselect::Memory` per body. The drone's centre of mass is
0.12 m from its body origin; the example decides once that flightweave positions are body
origins (`control_point` zero for free flight) and converts with
`BodyState::from_center_of_mass`.

---

## 9. Numeric analysis of school.json

Predictions, not results. 30 agents on a 3 × 5 × 2 grid at 12 m; radius 3.3 m; 14 m/s;
2 m/s²; obstacle radius 42 m at (0, 250, 0); travel 500 m along +Y.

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

**In trail.** If a leader brakes at once and its follower only after its commit and grace
(0.1 s), the follower closes by 13.3 × 0.1 = 1.3 m; the slack is 3.9 m.

**Time.** Path 505 to 508 m. 7.4 s acceleration + about 27.7 s cruise + 17.1 s arrival
curve + 2 s hold = **about 54 s** per agent against 90 s. Speed never plans above 13.3 m/s
and acceleration never above 1.8 m/s² (expiry braking 1.7), against checks at 14 and 2.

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

1. **One flight has been run, and it does not pass A01.** See section 15: 27 of 30 arrive,
   clearance holds, three agents end wedged near their berths. The berth entry is the
   first thing to fix; nothing else in sections 9 and 10 has been compared with realised
   trajectories yet (no crossing, A02, A03 variants or A04 run is on record).
2. **Cost when crowded.** One reference sweep per body per agent per tick is 7,500 sweeps
   for 84 agents before any candidate is evaluated. The provisional 2 ms p95 is at risk in
   crowded scenes; the levers are a cheaper far-field cull, fewer direction candidates, and
   only then a spatial index. Benchmark first.
3. **Low ids do more.** The fixed decision order gives low ids precedence in every tie and
   more of the dodging. Deterministic and stable, visibly asymmetric. Rotating the order
   would trade this for oscillation risk and is not proposed.
4. **Late, hard avoidance if the comfort cost is mistuned.** Check I alone only reacts when
   brake-outs touch. Early, gentle behaviour depends on check N, the tangent candidates and
   weights that are guesses.
5. **Timid near crossing traffic.** Preferring a clean stop makes agents slow down before a
   crossing vessel's lane more often than strictly needed, and one that cannot stop cleanly
   flies through on prediction alone (tier 1).
6. **Brake-to-rest is conservative in columns** behind a weaker agent: the follower is held
   to the pace its own brake-out allows until it overtakes.
7. **Moving and rotating frames.** Agents of groups with different rest velocities are only
   predicted over a finite horizon. A hard-turning leader, or a fast-spinning formation
   frame, erodes the guarantee for its own escorts (assumption 6).
8. **Hold on a jetselect pilot.** The capped tracker is example code that does not exist
   yet; until it is measured, the 0.75 m hold allowance is an assumption.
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
| `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE`, pinned revision, `FLIGHTWEAVE_JETSELECT_SOURCE_DIR` | `CMakeLists.txt` | C: the adapter is a separate target `flightweave_assembly` linking `jetselect::jetselect`; the core never does |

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
`FLIGHTWEAVE_REGISTER_ACCEPTANCE` registers its acceptance runs with ctest (off: they do
not pass yet).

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

Not changed although raised: no leg-start field was added to `AgentMemory` (risk 17); the
default `max_snapshot_age` stays 0.25 s (section 2 says when it binds); `attainable_acceleration`
is as specified (risk 16).

**First flight.** `flightweave_school fixtures/school.json`, no crossing, reference host at
60 Hz physics and 20 Hz coordination, GCC 13 and Clang 18 Release (identical state hash
`f18eb022d8aa1858`). This is one run, not an acceptance result.

| Quantity | Realised | Section 9 predicted |
|---|---|---|
| Arrived by 90 s | 27 of 30; 104, 110 and 124 did not | 30 |
| Arrival time of those that did | 53.5 to 54.9 s for 16 agents; 55.6 to 64.6 s for 10; 82.0 s for agent 130 | about 54 s |
| Smallest swept surface gap | 1.510 m (104 against 110, at rest near their berths); required 1 m | |
| Smallest gap to the obstacle | 4.30 m (agent 105) | 4 m or more |
| Peak speed, peak acceleration | 13.30 m/s, 1.800 m/s² | 13.3, 1.8 |
| Statuses over 54,000 agent-ticks | valid 50,692, waiting 2,465, blocked 843; no conflict, no rejected tick | |
| Largest tracking error against the reference | 0.39 m (agent 117), above the 0.25 m tolerance | |
| Cost | about 1 ms per coordination tick for 30 agents | |

What it shows. The transit and the detour behave as designed. The berth entry does not:
lane-mates 104 and 110 (berths 12 m apart, one behind the other) end at rest 2.8 m and
5.4 m from their berths with exactly the planning gap (1.5 m) between them, each limited by
the other, climb the stall ladder through a side flip and report `Blocked`; 124 ends 1.9 m
from its berth, `Blocked` with no limiter named, and its lane-mate 130 arrives only at 82 s.
The first is a two-agent deadlock, which section 4.9 had argued could not happen. The tracking error above tolerance has not been
traced. Both are open defects for the A01 work, not tolerated events.

