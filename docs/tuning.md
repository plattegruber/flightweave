# Tuning and diagnosis

Two kinds of numbers. `Style` is art direction, one per group: how a group looks while it moves.
`Config` is solver policy, one for the whole step: clearances, margins and timers. Nothing in
`Style` can weaken a clearance, a speed limit or an acceleration limit. Route, clearance and
manoeuvre limits outrank it by construction, not by weights.

Both may change on any tick without resetting `Memory`. A value outside its range rejects the
tick (`Problem::StyleOutOfRange`, `ConfigOutOfRange`); `validate()` tells you before you step.

**What has flown.** Every acceptance flight and benchmark uses `Style::loose()` and the default
`Config`. `Style::precise()` passes validation and the unit tests of the preference. **It has not
been flown in a whole scene.** Treat its numbers as a starting point.

## Style

In `style.h`. "Cruise" is the agent's cruise speed relative to its group's frame.

| Field | Unit | Range | `loose()` | `precise()` | What it does |
|---|---|---|---|---|---|
| `spacing` | m | [1e-3, 1e4] | 12 | 12 | Preferred centre-to-centre distance between members. `Agent::spacing`, when positive, replaces it for that agent (0, or at least 1e-3; `min_spacing`) |
| `neighbor_range` | m | [spacing, 1e5] | 30 | 20 | Members of the same group inside this range shape each other's preferred velocity. Members of other groups never do; they are traffic |
| `cohesion` | none | [0, 1] | 0.1 | 0 | Pull toward the centroid of those neighbours, up to `cohesion` × 0.25 × cruise |
| `alignment` | none | [0, 1] | 0.4 | 0.2 | Pull toward their mean velocity, at most 0.25 × cruise |
| `separation` | none | [0, 1] | 0.5 | 0.2 | Push away from neighbours closer than `spacing`, up to `separation` × 0.25 × cruise. Style, not safety |
| `stiffness` | 1/s | [0.2, 4] | 0.8 | 2.0 | How hard a member closes on its slot. Near the slot the closing speed is `stiffness` × distance, so 1/`stiffness` is the settling time constant |
| `rigidity` | none | [0, 1] | 0.3 | 1.0 | Share of the three flock terms that is removed. 0 is a school, 1 a formation that only tracks slots |
| `cruise_speed` | m/s | (0, ∞] | ∞ | ∞ | Speed cap relative to the group's frame. ∞ leaves it to `Ability::max_speed` |
| `response_time` | s | [0.1, 10] | 1.0 | 0.5 | Time constant with which a member closes a velocity error. Larger is lazier and smoother |
| `variation` | none | [0, 1] | 0.5 | 0.1 | Size of the persistent per-agent differences. 0 makes all members identical |
| `berth_inner`, `berth_outer` | m | 0 ≤ inner ≤ outer ≤ 1e5 | 15, 60 | 5, 20 | Variation and the flock terms fade from full strength at `berth_outer` from the slot to nothing at `berth_inner` |

**Variation** is derived from (seed, agent id) alone and never changes during a flight: cruise
speed down by up to 6 %, response time ±20 %, spacing ±15 %, detour margin up to +25 %, and a
lane offset of up to `spacing` / 4, each times `variation`. There is no per-tick randomness at any
setting. Change `Clock::seed` to get another school; the seed must then stay fixed for the life of
the `Memory`.

**Speed.** An agent's cruise is the smallest of `cruise_speed`, `Waypoint::speed_cap`, 95 % of
`Ability::max_speed`, and a cap from the length of its leg and its own braking. Cruise is the
speed an agent prefers. It does not bind avoidance: to get out of the way an agent may fly up to
95 % of `Ability::max_speed`, whatever `cruise_speed` says (a school held to 1.5 m/s reached
4.3 m/s clearing the track of a vessel that overtook it at 9 m/s). `Guidance::speed_cap` is the
cruise in force, raised on such ticks to the speed the order's own reference reaches, so a pilot
may enforce it. A `Waypoint::speed_cap` holds until the member has passed that waypoint (the
plane that halves the turn there), although it starts to steer for the next one up to a spacing
earlier; between the two the lower of the two caps applies. If a group must never exceed a speed, lower `Ability::max_speed`. The leg cap is
what makes a weak agent fly slower without being told to: in A02 the agent limited to 0.5 m/s²
chose 7.746 m/s on a 500 m leg where the others flew 13.3 m/s.

### The two presets

| | `Style::loose()` | `Style::precise()` |
|---|---|---|
| For | A school: visible spread, individual differences, soft slots | A drill formation: members track slots, almost identical |
| Flock terms | On, at 70 % (`rigidity` 0.3) | Off (`rigidity` 1) |
| Slot tracking | Soft, 1.25 s time constant | Stiff, 0.5 s |
| Individual differences | Half strength, fading within 60 m of the berth | A tenth, fading within 20 m |
| Flown | A01 to A05, the benchmark | Not flown |

`Style::loose()` is the default of `Group::style`. Start from a preset and change one field:

```cpp
group.style = flightweave::Style::loose();
group.style.cruise_speed = 8.0;   // m/s
```

### What to change for what

| You see | Try |
|---|---|
| The school bunches up along its length | Lower `cohesion`. At 0.3 the A01 school closed up until clearance held it apart; 0.1 is the default for that reason |
| Members drift too far apart or too uniform | `spacing`, then `variation` |
| Steering looks nervous | Raise `response_time`. Lower `separation` |
| Members arrive on their slots too lazily | Raise `stiffness` |
| Individual lanes still visible at the berth | Raise `berth_inner` and `berth_outer` |
| The group is too fast for the shot | `cruise_speed` |
| A formation breathes | Raise `rigidity` toward 1 |

**Keep `cohesion` well below `separation`.** Cohesion that separation cannot balance outside the
hard spacing closes the school up until the clearance checks hold it apart. That is safe and
looks stiff. With `loose()` the two balance at 0.8 × `spacing` = 9.6 m between centres, which for
two 3.3 m drones is still inside the 10.1 m comfort distance. So the selection declines part of
what the style asks for: in the A01 baseline 4,078 of 32,940 agent-ticks carry the reason
"avoiding an agent", every one of them decided in tier 0.

**`spacing` below the hard separation is legal and can never be met.** With the default `Config`
two holding drones of radius *r* need 2*r* + 1.5 m + 2 × 0.75 m between slots (the gap with both
tracking tolerances, plus a hold allowance each): 9.6 m for the 3.3 m drones of the fixture, whose
grid has 12 m.

## Config

In `settings.h`, with every range. The defaults suit the fixtures. The ones you are most likely
to touch:

| Field | Default | What it does |
|---|---|---|
| `safety.min_surface_gap` | 1.0 m | The hard gap between any two proxies. `Contact::margin` adds to it per contact |
| `safety.tracking_tolerance` | 0.25 m | Allowance per guided agent for the pilot being off the planned path. Added to every required separation |
| `safety.speed_fraction`, `acceleration_fraction`, `contingency_brake_fraction` | 0.95, 0.90, 0.85 | How far inside `Ability` guidance plans |
| `safety.arrival_brake_fraction` | 0.60 | Arrivals are planned at this share of the contingency braking. Lower is gentler and earlier |
| `safety.order_grace_ticks` | 1 | Ticks an order may outlive its own before the pilot must brake. 0: one late `step()` makes every agent brake |
| `selection.comfort_margin` | 2.0 m | Extra gap sought beyond the required one. A preference |
| `routing.detour_margin` | 3.0 m | How far outside the required separation a detour passes an obstacle |
| `routing.brake_leg_fraction` | 0.2 | Share of a leg that braking may take; sets the leg speed cap |
| `routing.max_target_age` | 0.5 s | A group track older than this is stale |
| `progress.waiting_after`, `sidestep_after`, `flip_after`, `blocked_after` | 2, 4, 8, 15 s | The stall ladder, below |

So with the defaults two guided agents are kept 1.0 + 2 × 0.25 = 1.5 m apart at the surface, and
are steered to keep 3.5 m when that costs little. A guided agent and a contact: 1.25 m plus the
contact's margin.

The selection weights (`weight_deviation`, `weight_effort`, `weight_change`, `weight_comfort`)
are the values the design was frozen with. They were not tuned and there is no guidance for
changing them.

## A stuck or misbehaving group

### First, read what the library already says

Every order carries a `Status`, a `Reason` and the body that limits it. Every group has a report.
No debug sink is needed for any of this.

| You see | It means | Do |
|---|---|---|
| `Result::status == InvalidInput` or `CapacityExceeded` | The whole tick was rejected. No drone got a new order; the old ones run out into a stop after 0.1 s | Read `Result::problem`, `offending_kind`, `offending_id`. Call `validate()` for the full list |
| `Status::MissingTarget`, `GroupReport::target_missing` | The agent's group, the frame's anchor or its track is not in the snapshot | Supply it. The agents keep their motion under protection meanwhile |
| `Status::StaleTarget` | `Frame::age` is above `routing.max_target_age` | Send fresher tracks, or raise the limit |
| `Status::NoControl` on a drone you expected to fly | `FlightState` is not `Active`, `Ability::authority` is 0, or the pilot reported `NoControl` | |
| `Status::LimitedAuthority` | The pilot is not delivering what was ordered, or the snapshot does not show the motion that was ordered | Check `Ability` against the real body. Check that snapshot positions and velocities are the realised ones |
| `Status::Waiting`, `Reason::Stalled` | No progress for 2 s. The order's `limiting_id` is what it waits for | Usually resolves by itself |
| `Status::Waiting`, `Reason::AvoidTraffic`, `AvoidObstacle`, `AvoidAgent` or `YieldPriority` | The agent's station lies on the track of a body that will not go round it. It has left for a point clear of the track (`target_position` is that point) and returns when the body has gone by | Nothing. If it happens every lap, move the slot |
| `Status::Waiting`, `Reason::RestTransition` | The group's velocity changed; the agent keeps its old contingency until a brake-out to the new velocity is clear | Nothing |
| `Reason::GoalInsideKeepOut` | The slot is too near an obstacle to be held (less than `min_surface_gap` + margin + `tracking_tolerance` + the hold allowance from its surface, 2 m with the defaults), or it is inside the obstacle's detour radius (another `detour_margin`, 3 m) and the agent has stalled on the way to it. A slot between the two is routed to round the obstacle and held | Move the slot |
| `Reason::RouteBlocked`, `GroupReport::needs_new_route` | A member is outside the corridor of its run, or the local detour leaves the corridor or would chain round more than three obstacles | Supply a new route |
| `Status::Blocked`, `host_assist` | No progress for 15 s. Sidestep and flip were tried | See below |
| `Status::UnavoidableConflict`, `host_assist` | No attainable manoeuvre keeps the gap. `time_to_violation` says when | See below |
| `GroupReport::ready` never true | Some guided member has not held its slot for `ArrivalPolicy::hold_time` | Compare `arrived` with `guided`; find the member by its order |

### The stall ladder

An agent that has not come `progress.progress_epsilon` (0.5 m) nearer its target climbs a ladder:

| Without progress for | It |
|---|---|
| 2 s | reports `Waiting` |
| 4 s | adds a sidestep of 0.3 × cruise round whatever limits it, no faster than it is asked to fly at its berth |
| 8 s | flips its passing or detour side, once, and no sooner than 5 s after a previous flip |
| 11.5 s | if the agent in its way is stalled as well, one of the two backs straight away from the other for 10 s, up to three times both radii between centres (the one that is not yet at its berth first, then lower priority, then higher id; the other at 15 s if that did not help), once per stall |
| 15 s | reports `Blocked`, sets `host_assist`; its group reports `corridor_blocked` or `needs_new_route`. If its route is blocked as well (`RouteBlocked`) it comes to rest there until the way is open |
| 30 s (`blocked_after` + 3 `flip_cooldown`) | gives up: no sidestep any more and the comfort distance to other agents again. It comes to rest in front of what is in its way, still `Blocked`, and flies on when that has gone |

Progress is measured as path left to fly, not bare distance, so an agent that must first brake
and turn back to a target behind it is not called stalled. A target you put more than 0.5 m
from where it was starts the ladder afresh. From the third step to the last the agent also
does not keep its comfort distance from other agents (never the required gap). Gridlock among
several agents is detected and reported. Beyond the pair of the 11.5 s step it is not solved.

### When an agent is `Blocked`

The library has run out of local answers and is asking you. What a host can do:

- **Reassign the slot.** The known case is a member of a crowded school that ends in a pocket
  between berths that are already held, or whose berth is enclosed by them
  ([limitations.md](limitations.md#known-weak-points)). Slots are yours to give. The order names
  the holder in its way (`limiting_kind`, `limiting_id`): give the blocked agent that holder's
  berth and send the holder on toward the berth that could not be reached; if another holder
  stands on its straight line there, hand on again. `fwhost::BerthExchange`
  (`host/include/flightweave_host/reassign.h`, about 100 lines) does exactly this on the
  reference host and is tested: an enclosed berth in a block of 27, and the crowded benchmark
  scene in the seven flights that still strand a member, where it brings everyone home.
- **Give the group a route** (waypoints) round what blocks it, and bump `Group::revision`.
- **Move what blocks.** `GroupReport::blocking_kind` and `blocking_id` name it.
- **Raise its priority.** `Agent::priority`: the higher value decides first and is given way to.

### When an agent reports `UnavoidableConflict`

With `Reason::InvariantLost`, between cooperating agents: the certified separation was broken
from outside. The causes seen:

- a fresh `Memory{}` with agents already too close (the first tick has no plan to fall back on);
- an agent that appeared, or was switched to `Active`, close to others;
- a pilot further than the tracking tolerance from its reference, or one that exceeded the cap;
- an `Ability` that promises more braking than the body has;
- a `Config` change that tightened a clearance.

With `Reason::ConflictImminent`: traffic, an uncontrolled agent or an obstacle is predicted inside
the gap and no stop or turn avoids it. A non-yielding mover that turns outside its declared
`velocity_uncertainty` and `acceleration_bound` causes this.

The order is still finite and within the cap: it is the manoeuvre that keeps the largest margin
for the longest. In A03's deliberately unavoidable scene both agents were ordered 1.8 m/s² apart
on the first decision, and after the pass both flew back to their finishes without help.

### Reading a debug row

Turn on the debug sink for the agent ([api.md](api.md#debug-records)), or with the runner:

```sh
build/examples/flightweave_school --crossing --agent 111 --debug out/a111.dbg.csv
```

One row per coordination tick. The columns that answer most questions:

| Column | Meaning |
|---|---|
| `candidate` | Which manoeuvre won. 0 hold, 1 preferred, 2 repeat of the last intent, 3 coast, 4 brake, 5 keep the last certified plan, 6 and 7 tangent past the limiter, 8 to 15 a nudge beside the preferred, 16 to 29 full acceleration along an axis or a corner |
| `tier` | 0 clear. 1 flying on is clear but an emergency stop would not be. 2 safe to stop, must correct course later. 3 predicted conflict with traffic. 4 certified separation lost |
| `limiter_kind`, `limiter_id`, `limiter_check` | The body that turned the preferred manoeuvre down, and by which check: 1 invariant, 2 clean stop, 3 intent, 0 none (a comfort matter only) |
| `pref_gap`, `pref_time` | Closest approach of the preferred manoeuvre to it |
| `sel_gap`, `sel_time` | The same for the chosen one |
| `required_gap` | The surface gap that body must be given |
| `cruise`, `distance` | The speed cap in force and the distance to the slot |
| `requested_acc`, `attainable_acc`, `authority` | What the preference asked, what planning allows, and the authority scale |
| `stall_stage`, `stalled_for` | 0 none, 1 waiting, 2 sidestep, 3 flipped, 4 blocked |
| `changed` | Bit mask of what differs from the last tick: 1 order kind, 2 candidate, 4 limiter, 8 passing side, 16 detour, 32 phase, 64 status, 128 group, 256 rest velocity |

What healthy looks like: in the A01 crossing flight every one of the 32,940 decisions is tier 0,
and 26,520 of them are candidate 1, the preferred manoeuvre. In A01 and A02 a decision in tier 3
or 4 means an assumption was broken, and is a defect to investigate.

Patterns:

- **Candidate 1, tier 0, no limiter:** flying its preference. If the motion is still wrong, the
  preference is: look at `pref_v*`, `goal_v*` and the `Style`.
- **Candidates 6 to 15 with a limiter:** steering round that body. Expected.
- **Candidate 5 (keep) or 4 (brake) for many ticks with the same limiter:** held behind it. If
  `stall_stage` rises, it is stuck.
- **`authority` below 1:** the pilot is not delivering. Everything else follows from that.
- **`phase` alternating between `avoid` and `approach` every few ticks:** a labelling flicker
  seen on agent 107 in A02 while it went round a parked neighbour. The orders were smooth.

A trace (`--trace`) has the realised motion and the realised gap to the nearest body beside each
order; `tools/plot_trace.py --agent <id>` draws it.
