# flightweave design record, release B

Release B: moving, turning sockets; staged approaches with a certified way out; a one-to-one match
of agents to sockets (acceptance B01 and B02). Release A is in [design.md](design.md), and
everything there holds unless this page says otherwise.

**Status of this document.** It is the agreed design. What exists is the interface: the public
headers, the validation of the new fields, `reference()` for the new order, and internal headers
that specify every function. The functions themselves are stubs, marked `FLIGHTWEAVE_STUB`: `step()`
refuses a snapshot that uses sockets (`Problem::NotImplemented`) and `assign()` answers
`AssignStatus::NotImplemented`.

**Where the numbers come from.** The core of sections 4 to 7 was written once as a throw-away
prototype inside a copy of `step()`, and flown against a 60 Hz point mass with a limited attitude
loop and a checker that reads only that truth. Figures marked **(P)** are from it. They say what the
implementation should reach; they are not results of the code in this repository, and none of them
is an acceptance result. Figures marked **(E)** were measured by the authors of the three competing
designs with other prototypes and not repeated.

Contents: [decisions](#1-decisions) · [contract](#2-the-contract-in-one-page) ·
[keep-out](#3-the-keep-out-and-the-one-pair-that-may-break-it) · [in the
corridor](#4-in-the-corridor) · [order, pilot, attitude](#5-order-pilot-and-attitude) ·
[states](#6-the-states-of-a-docking) · [turns](#7-turns-waiting-and-deadlock) · [assign](#8-assign)
· [safety](#9-safety-what-is-claimed-and-on-what-assumptions) · [fields, memory,
cost](#10-fields-validation-memory-and-cost) · [parameters](#11-parameters) ·
[acceptance](#12-how-b01-and-b02-are-flown-and-judged) · [modules](#13-modules-and-integration) ·
[corrections](#14-what-the-reviews-found) · [risks](#15-known-risks) · [release
C](#16-what-stays-open-for-release-c)

---

## 1. Decisions

Three designs were proposed and judged by two adversarial reviews. They agreed on the outline: a
staging point on the axis, a funnel, a retreat along the axis when orders stop. They differed in
what is certified and against what. The rows below are the outcome.

| Topic | Decision | Why | Rejected |
|---|---|---|---|
| Where the keep-out is broken | One pair (agent, owner of its socket), only while the **shoe** is in the socket's funnel. Every other pair, and this pair elsewhere, keeps release A's checks | It is the smallest exemption that lets a latch close, and a checker can judge it from the truth alone | Shrinking the owner's proxy, or a lower gap for "docking" agents: other bodies would lose clearance too |
| Contingency in the corridor | Coast along with the turning body, retreat with one constant acceleration, brake to the owner's velocity | Next to a turning body neither holding a velocity nor braking is safe. Contact when orders stop **(E)**: brake 53 %, coast 16 %, riding along 11 % of the states, this one 0 of 208,883 | A retreat that turns with the owner (needs a pilot that knows the owner); a plain coast outward at 3 m/s (starts too slowly near the seat) |
| What an order starts from | The realised state, every tick | An agent that is off its line has a certificate for where it is | A nominal point sliding down the axis with the agent assumed near it: certifies a state the body is not in |
| Proof for the owner | Interval by interval: the chord between two nodes lies in one of the two allowed regions, and how far the path bows from it is bounded from the actual accelerations | A proof for the whole path in steps of 0.05 to 0.1 s | Sampling; a hard-coded curvature allowance |
| Order | `OrderKind::Approach` with two more stages, evaluated by `reference()` as a motion of the body origin | The pilot needs nothing new but the attitude; the way out is in the order and works with no fresh data | `go_to` on the socket (no acceleration limit, no way out); a table of samples |
| Who commits a match | The host, by `Agent::docking = {socket, Approach}` on every tick | The brief: the host owns locks and assignment. `step()` keeps no opinion of its own | `step()` calling `assign()`; a commit event |
| Lock acknowledgement | `FlightState::Excluded` with `docking.socket` set | Exists already, is level-triggered, survives save and replay | A lock event; a socket field the host must keep in step with it |
| Size of the owner | The library covers the docked agents itself, from the slot pose | Growing the proxy at the moment of the lock (10 to 14.97 m) put agents nearby inside the keep-out at once **(E: 44 ticks)** | "The host enlarges the proxy" |
| Waiting | On a sphere round the owner that does **not** turn with it, beyond where a retreat ends | Turning places failed at high spin and stood where a retreat ends (deadlock at w = 0.1 rad/s) **(P)** | Waiting at a point further out on the axis |
| Letting go | `Phase::ReadyToRelease` says when the way out is clear of everybody, with 1 m to spare | An agent that appears beside others without a certified way out breaks the induction: 273 conflict ticks in 3 flights **(P)** | Unlock at any time (still accepted, just not certified) |
| Unknown accelerations | A learnt bias, limited to the declared uncertainty | Without it 60 of 555 flights never became ready under a steady push **(E)** | An integrator on the position error (winds up while waiting) |
| Match | Exact least cost in integers, shortest augmenting paths, one canonical answer | 256 by 256 in 4 to 5 ms, 24 ms at worst **(E)**; bounded; optimal | Greedy nearest; an auction (time depends on the prices); floating-point costs (ties depend on order) |
| Price of change | One price per committed pair that is broken | "How much must a new match win by" has one answer in seconds | A factor; a price per agent moved that a newcomer does not pay |
| Contradictions about one agent | `Reason`s of that agent, not `Problem`s | A rejected tick stops guidance for everybody | Rejecting a tick because a socket is missing |

---

## 2. The contract in one page

`docking.h` has the life cycle of a docking in six steps, for a user. In short:

1. `Snapshot::sockets` on every tick, in the axes of their owner, a `Contact`.
2. `Agent::docking = {.socket = K, .command = Approach}` on every tick commits the match. Leaving
   the command out, or naming another socket, is the same as `Withdraw`.
3. `step()` answers with ordinary orders up to the staging point, `OrderKind::Approach` in the
   corridor, and `Phase::ReadyToLatch` when the tolerances have been held.
4. The host latches and sets `FlightState::Excluded`, keeping `docking.socket`.
5. `command = Withdraw` cancels. Outside the corridor it takes effect in the same tick.
6. To undock: `Withdraw` while still `Excluded`, wait for `Phase::ReadyToRelease`, then `Active` on
   the next tick.

The library never latches, never decides on a match inside `step()`, never moves an agent to another
socket and never reports ready while a tolerance is not met. It cannot see hulls. The host promises
that a hull whose shoe is in the funnel, turned as ordered to within `capture.angle * (1 +
min(depth, 1 m) / 1 m)`, touches nothing fixed to the owner.

---

## 3. The keep-out, and the one pair that may break it

Notation (also in `core/src/socket.h`): owner at o, velocity V, attitude R, angular velocity w;
socket p, axis n (out), attitude Q, in owner axes; shoe offset c in body axes. The **seat** s = p −
Q c is where the body origin is when docked. The **depth** ξ of a shoe is measured along n from the
socket; N = R n.

- Socket: o + R p, velocity V + w × R p. B01 at t = 0: (3,0,0) + (0,0,0.1) × (10,0,0) = **(3,1,0)
  m/s**.
- Drone 3.804 × 4.016 × 3.054 m, bounding sphere 3.3 m, shoe (0,0,1.67). In B01 the docked body has
  its +z against the axis, so s = (11.67, 0, 0): 3.3 m sphere and 10 m sphere overlap by 1.63 m,
  while the hull stands 0.143 m off the face.

**Keep-out distance.** S = full_radius + radius + min_surface_gap + tracking_tolerance + margin.
From |b − o| ≥ S on, release A's own check against this owner holds and nothing is exempt. B01: 10 +
3.3 + 1 + 0.25 = **14.55 m**. The cassette (half extents 7 × 12 × 5.65 m, R = 15.0 m, seats at x =
±5, y = ±5.55, z = −5.65, axis −z): **19.55 m**.

**Funnel.** Depth ≥ −capture.position and distance from the axis ≤ funnel_radius + funnel_slope ·
max(ξ, 0). Defaults 0.10 m and 0.25.

| Pair | Region | Checks |
|---|---|---|
| agent and the owner of its socket | \|b − o\| ≥ S | release A: I at the owner's velocity, else F |
| the same | nearer than S | the shoe is in the funnel, attitude inside the envelope, and a certified way out exists (section 4.3). No I, F or N against this owner |
| agent and any other body, docked neighbours at the same owner included as spheres of theirs or of the grown owner | everywhere | I, F and N as in release A, on the approach's own paths |
| two agents in two corridors of one owner | everywhere | I, F and N; 1.5 m between the spheres |

**Speeds inside.** Closing at most `approach_speed` (0.5 m/s), and never more than u(ξ) = sqrt(2 B ξ
+ g²) − g with B = 0.35 · 1.8 = 0.63 m/s² and g = B / k = 0.63 m/s: 0.32 m/s at 0.4 m, 0.09 m/s at
0.1 m, falling exponentially at the end. On the way out the retreat may use the whole contingency
brake.

**The owner's size.** Everybody but the agent itself sees the owner large enough for every seat that
is taken or being approached (`grown_radius`). The agent itself sees it with every *other* seat
filled (`full_radius`), whether or not they are, so S does not jump while it is inside. With the
cassette both are 15.0 m: a docked neighbour reaches 10.47 + 3.3 = 13.8 m. A compound owner that is
in use counts as one sphere; two drones beside a large flat vessel are therefore kept further out
than they need be (risk 6).

---

## 4. In the corridor

### 4.1 Staging

The staging point is the point on the axis where the body origin is full_radius + radius +
`staging_gap` from the centre: 17.3 m in B01 (ξ = 5.63 m), 22.3 m at the cassette (ξ = 13.7 m). It
moves with V + w × r and the agent holds on it with release A's `Hold`, the control point being the
body origin so that turning does not move it.

Why 4.0 m and not the least possible: a Hold on a turning point may stray by the comfort margin and
what the turn costs, so an agent can be held only from about 1.25 + 2.0 + 0.1 |w| S on. A gate at S
+ 1.25 m, as first proposed, could not be reached. A `Socket::staging` that is nearer than that is
refused with `StagingTooClose`.

### 4.2 The control law (`approach_law`)

In axes that turn with the owner, with x the velocity relative to V + w × r and e the position
error:

    a = G (−u N − k e_side − x) + u_ff N + 2 w × x + w × (w × r) − w × (w × R Q c) − bias

G = min(2, 1/(2 dt)), k = min(1, G/2). One constant acceleration for one period, from the realised
state extrapolated over the orders in flight. The bias is an exponential average (0.1 per tick) of
the acceleration nobody ordered, relative to the owner, cut to the declared uncertainty.

Candidates, first tier 0 wins, else `better()`: `preferred` (approach_speed), `nudge` (a quarter of
it), `coast` (stay), `brake` (leave now), `keep` (what is left of the last plan). On the way out
only the outward law, `brake` and `keep`. All go through release A's `evaluate()` against every body
but the owner.

### 4.3 The way out, and its certificate (`retreat.h`)

    orders in flight | commit, dt | coast ac, Tc | retreat A, T | brake at b to V | V for ever

Tc = one grace tick + response time. ac = w × (w × r) keeps the body turning with the owner while
nobody knows yet that orders have stopped. A is one constant acceleration, at most the contingency
brake (1.7 m/s²), that leaves along the axis and leads its turning; its size is found from a
quadratic, with five leads tried and the one with most room taken. T ends where the path is outside
S for good. **It must retreat along the axis**: at B01's contact the seat moves at 1.17 m/s
sideways, and stopping relative to the owner's centre would let the socket's neighbourhood run into
the shoe.

In every interval between two nodes the body is outside S + growth, or its shoe is in the funnel,
with room to spare for

- growth(t) = uncertainty · t²/2: what the owner's motion and the pilot may be wrong by,
- the bow of the true path from its chord, from the actual accelerations and spin,
- the present attitude error times |c|.

`check_retreat` in `retreat.h` has the formulas. Two things there are easy to get wrong. "Outside a
sphere" is not convex, so the distance of the chord is measured and not that of its ends. The funnel
has a kink at depth 0 and is convex on either side of it only. A first version that judged nodes one
by one missed both, by millimetres. Judged by intervals the same flights are certified, with the
same times, except the cassette about x at 0.15 rad/s, which is now refused.

Worst cases **(P)**: B01 is inside S for at most 1.85 s after the last order, the cassette 3.8 s,
top speed relative to the centre 6.9 m/s. The way out ends at about twice the depth of S.

### 4.4 Entry (`entry_test`, `corridor_forecast`)

Let in only if, at once: on station within 0.25 m and 0.10 m/s; turned to within 1° and 1°/s; nobody
else in the corridor; a certified way out exists from **every** depth on the way in, at this
approach speed, or half, or a quarter; no body is forecast to come through until latch_time after
arrival; and the first plan is tier 0. The entry test is what makes a socket that turns too fast a
*refusal outside* (`SpinTooFast`) and not a surprise inside.

Limits found **(P)**: B01's sphere up to w = 0.24 rad/s (turn_share · turn_rate), the cassette
turning about its x axis up to 0.14 rad/s, there at a lowered approach speed (ready after 124 s, not
44).

---

## 5. Order, pilot and attitude

`Guidance` for `Approach` (all of it a motion of the **body origin**; the shoe is where the attitude
puts it):

| Seconds since the order | Acceleration | `reference().expired` |
|---|---|---|
| [0, commit_time) | `acceleration` | no |
| [commit_time, expiry) | `coast_acceleration` | no |
| [expiry, expiry + retreat_time) | `retreat_acceleration` | yes |
| from there | toward `rest_velocity` at `fallback_brake`, then none | yes |

expiry = (valid_until_tick − issued_tick) · dt. Start: `position`, `velocity`. Attitude through all
stages: `turned(orientation, angular_velocity, t)`; also on the ordinary orders on the way to the
staging point. `target_*` is the socket itself at second 0.

- **Fresher data.** `reference_tracking(order, dt, t, now)` shifts position and velocity by how far
  the socket is from where the order expected it, by no more than the capture tolerances, and only
  while the order is in force. Optional. It is a function of its own because hosts take the address
  of `reference()`.
- **Pilot, position.** Feed-forward `r.acceleration`; steer to r.velocity + sat(w0/2 · (r.position −
  p), half the velocity tolerance) at rate 2 w0, w0 = 2 rad/s: the loop the reference pilot has for
  `Hold`, on the body origin. Limited by `acceleration_cap`.
- **Pilot, attitude.** e = rotation vector from the body's attitude to the reference's. Wanted rate
  = w_ref + ê · min(1.5 |e|, turn_rate, sqrt(1.4 · turn_acceleration · |e|)); the rate changes by at
  most turn_acceleration · h. Drone: 0.3 rad/s, 0.5 rad/s².
- **jetselect.** As for `Velocity` in [design.md section 8](design.md#8-order-kinds-and-jetselect):
  `Translation::match` on a setpoint that moves by at most limit · h per tick, control point = the
  body origin (zero), plus `Attitude::orientation` with the reference's angular velocity as
  feed-forward. Never `go_to`: it brakes at about 7.4 m/s². `control_point` of the order is the
  shoe, for the host's displays and checks; steering by it would make the attitude error a force on
  the position.
- **Accuracy.** Required for 0.5 s: 5 cm, 0.05 m/s, 1°, 0.5°/s. Reached and held for 20 s after
  ready **(P)**: 10.6 mm, 10.1 mm/s with 0 to 4 ticks of latency, 0.1 s of thrust lag, 5 % thrust
  error, 0.3° attitude bias, 5 mm and 5 mm/s of noise (one at a time).

**Who turns.** Only the agent. While flying to the staging point it is already ordered to the docked
attitude, so aligning costs time only if the turn takes longer than the flight. The owner is never
asked to do anything.

---

## 6. The states of a docking

`DockStage` in Memory; a stage is per agent with a docking. `wanted` = command Approach for this
socket and no reason against it (list in `dock.h`, `resolve_docks`).

| From | Event | To | Order, phase, reason |
|---|---|---|---|
| none | command Approach | Transit | `Hold`/`Velocity` to the waiting or staging point, `Staging` |
| Transit | next for the corridor (`front`) and on station | Staged | `Hold`, `Align` |
| Transit | not next | Transit | waits, `Waiting`: `SocketTaken`, `CorridorTaken` |
| Staged | off station (pushed, gave way) | Transit | `Staging`; keeps its turn |
| Staged | aligned, entry tests pass | Inside | `Approach`, `FinalApproach` |
| Staged | a test fails | Staged | `Waiting`: `Aligning` (status Valid), `CorridorTaken`, `CorridorSwept`, `SpinTooFast` |
| Staged | could not enter for turn_time and somebody else could use the turn | Transit, stepped back | goes to a waiting place, no turn for turn_time |
| Transit, Staged | Withdraw, None, or another socket named | none (or Transit for the other one) | ordinary agent in the same tick |
| Transit, Staged | locked by the host | none | order `None` |
| Transit, Staged | socket or owner gone, or its track too old | Transit | `MissingTarget`, `SocketMissing`; release A's order without a goal |
| Transit, Staged | socket Occupied, Closed or locked by another | Transit | waits outside, `SocketTaken`. The match stands |
| Transit, Staged | it may not dock here now: `CannotDock`, `StagingTooClose`, `SpinTooFast`, `OwnerManoeuvring` | Transit | waits outside, `Waiting` with that reason. The first three also lose the turn |
| Inside | all tolerances for hold_time | Inside | `ReadyToLatch`, for as long as it stays true |
| Inside | tolerance lost after ready | Inside | `FinalApproach` again; the hold time starts anew |
| Inside | Withdraw, None, or another socket named, **at any depth** | Leaving | `Withdraw`, `Withdrawing` |
| Inside | socket Occupied, Closed, taken; owner accelerates too much; spins up; turn ability lost | Leaving | `Withdraw` with that reason |
| Inside | socket gone, moved in the owner's axes, or owner gone or its track too old | Leaving | leaves by the remembered socket and owner, `SocketMissing` |
| Inside | a body forecast through the corridor | Inside | `preferred`, `nudge`, `coast` drop to tier 2: a certified leave wins, `CorridorSwept` |
| Inside | out of the funnel or beyond the attitude envelope, nearer than S | Leaving | `OffApproach` |
| Leaving | wanted again, depth ≥ 1 m, well inside the funnel, aligned | Inside | `FinalApproach` |
| Leaving | outside: the plain brake is certified | none, or Transit if still Approach | ordinary agent; back of the queue |
| Inside, Leaving | locked by the host, **ready or not** | none | order `None`; the owner is as large as it was, so nothing jumps |
| Inside, Leaving | not in the snapshot | none | as in release A |
| Inside, Leaving | not guided any more (`Uncontrolled`, no authority) | Leaving | order `None`, `ControlLost`; when control comes back it is taken up from where it is |
| any | its group or slot changes | unchanged | the slot is not used until the docking ends; then the new one |
| any | tick rejected, orders late | unchanged | the pilot flies the order: after expiry it leaves |
| locked (no stage) | command Withdraw | none | order `None`; `ReadyToRelease` while the way out is clear |
| none, Transit, Staged | Active, shoe in the funnel of the socket it names, nearer than S; any command | Inside | wanted: as above; else Leaving in the same tick |

After a rejected tick or a missed one the agent may be on its way out when the next order comes.
That order starts from where it is; `Inside` continues inwards if it is still in the funnel.

At release the body has the velocity of its seat, V + w × R s, and the shoe that of the socket: the
departing point keeps its tangential velocity because nobody changes it.

---

## 7. Turns, waiting and deadlock

- **Corridor.** One per socket, or one per value of `Socket::corridor`. One agent is in it at a
  time, until it is locked or outside. Neighbours whose spheres would come nearer than 1.5 m when
  docked side by side must share one: at the cassette, seats 10 m and 11.1 m apart have 3.4 m
  between them and need not.
- **Who is next.** Higher `Agent::priority`, then longer waiting, then lower id. Only the next one
  goes to the staging point.
- **Where the others wait.** At rest relative to the owner's centre on a sphere of radius |s + n x|,
  x = max(ξ_staging, 2 ξ(S)) + 2 radius + 1.5 + `waiting_distance`, in the direction they came from,
  each rank a berth (2 radius + 3.5 m) further out. B01: 29.5 m. That is beyond the end of a retreat
  (which gathers speed up to S and needs as much again to stop).
- **Occupied by something else** (`Occupied`, `Closed`): the agent waits outside as above; if it is
  inside it leaves. The host reopens the socket and it resumes, without a new command.
- **Another body in the corridor.** Forecast before entry until latch_time after arrival. A body
  that turns into the corridor later is met by leaving, as far as there is time (section 9).

**Why nobody waits for ever.** Inside corridors no one waits for anyone outside, and every way out
is certified against those who wait. So the only things that can hold a corridor are an agent that
is ready and a host that does not latch (the host's business: it sees `ReadyToLatch`), and one that
is next and cannot enter. The second steps back after turn_time when somebody else could use the
turn, waits at least turn_time and joins at the back. Rotation of turns, not a proof: a set of
sockets where nobody can ever enter stays waiting and says why, agent by agent.

Measured **(P)**: four neighbours with corridors of their own all locked in 49 to 64 s for w = −0.15
to 0.2 rad/s; the same four through one corridor in 171 to 182 s; 270 random flights with 1 to 8
drones and cancels, undocks, noise and latency: 618 of 622 docked within 330 s, the other four on
their way (node by node certificate; 131 of the flights repeated with the final one: 317 of 320).

---

## 8. `assign()`

A pure function: the snapshot, what the last `step()` returned, a policy; out come matches and seats
with reasons. It changes nothing; the host commits what it likes of the answer. Module by module:
`roster.h`, `travel.h`, `match.h`.

**Objective**, in this order:

1. as many required seats filled as possible (each empty one costs 2^52);
2. the least sum, in whole milliseconds, of arrival estimate + `PairCost::seconds` per filled seat,
   `keep_price` (5 s) per committed pair broken, `empty_price` (600 s) per optional seat left empty;
3. of all matches with that sum, the lexicographically smallest list of agent ids by ascending
   socket id.

Optional seats do not outrank time: an optional seat nobody can reach within 600 s stays empty.

**How the keep price gets into a linear cost.** cost(s, a) = t + pair + (committed ? 0 : keep),
price of an empty optional seat = empty + keep. Every seat then pays keep unless it holds the agent
committed to it: a constant plus keep per broken pair.

**Continuity.** A new match wins only if it saves more than 5 s per pair it breaks: two agents trade
seats only for more than 10 s. With ±2 s of noise on the estimate no match changed **(E)**. An agent
in a corridor is never moved.

**Settled before the match**, and never moved by it: locked; in a corridor for its socket; pinned. A
pinned pair is kept whatever it costs and even if the traits do not fit: the host said so. Pinned to
a missing socket or one with somebody else in it: `PinUnusable`.

**Not open.** A seat that is Occupied or Closed can only be kept by the agent that is committed to
it, which then waits outside. It is `missing` all the same if it is required. So an occupied seat
does not cancel its waiter, and does not draw new agents.

**Infeasible.** `feasible` is true only if every required seat is open and matched, or locked.
Otherwise the answer is still the best match, `Seat::missing` marks the empty ones, and `in_cause`
marks a least cause for the lowest one with `TooFewAgents`: the smallest set of seats holding it
that is closed under "the agents who could sit here sit there", n seats and the n − 1 agents that
are all they can have (Hall).

**The estimate** is for one agent flying **alone**: round the owner's keep-out, with release A's
ramp, cruise, brake and exponential end; turning if that takes longer; the corridor; the hold time.
Mean error 0.43 s for lone flights **(E)**. With company it is a lower estimate: queues and traffic
are not in it, and the field is called `arrival_alone` for that reason. It decides matches, never
"ready".

**Bounds.** O(S² A), scratch 4096 + 96 S + 96 A + 4 S A bytes (315,392 at 256 by 256). Integer sums:
at most 2^20 empty optional seats at 1.1 · 10^9 ms stay below 2^52, and potentials stay within one
required price of zero.

**Berths of release A** are not handed to it. As sockets of a parked school they could be; tried
**(E)**, the crowded case took 152 s where `fwhost::BerthExchange` takes 92 s. The two stay
separate.

---

## 9. Safety: what is claimed, and on what assumptions

**Claim B.** If all orders stop at any tick at which an agent in a corridor had a tier 0 to 3 order,
then until it is outside S its shoe stays in the funnel; once outside it stays outside; and all the
while it keeps the required gap from every other agent with the same rest velocity and from every
body at rest in the owner's frame. Release A's claim for all other pairs is untouched.

**Argument.** The certificate of section 4.3 covers the owner for the whole path. For the others the
path is an ordinary contingency, checked by I like any other; `keep`, the remainder of last tick's
plan, is always a candidate, so the induction of release A goes through. An agent enters only with a
tier 0 plan.

**Assumptions**, besides those of release A:

1. The owner's motion departs from constant velocity and constant angular velocity by at most
   `motion_uncertainty` (0.05 m/s²) at the agent's distance, for as long as the way out takes (up to
   4 s). |w| and |r| have no other limit than that the entry test passed.
2. The pilot flies the order to within `pilot_uncertainty` · 1.7 = 0.034 m/s² of acceleration and
   keeps turning at the ordered rate after orders stop; its attitude error does not grow.
3. Thrust along the outward axis is available at the docked attitude: axis limits in that direction
   are > 0 and truthful, and the whole contingency brake can be had there.
4. The host's promise about the hull (section 2), and sockets that say where they are.
5. The way in and out is planned only through the funnel. Another body that starts to turn towards
   the corridor after entry is **not** covered: checks F and N see it, and the agent leaves if it
   can.
6. The agent entered with this library's order. One unlocked without `ReadyToRelease` has a way out
   from the owner, but nobody has checked it against others.

**Not claimed**: hull clearance as such; liveness; a bound on the time to dock; anything when the
owner manoeuvres harder than declared (the agent leaves, `OwnerManoeuvring`, on the certificate it
had).

**Evidence of the prototype (P).** Orders were cut at every tick of the approach: 43,944 cut-offs
with spheres and the cassette, w from 0 to 0.24 rad/s about three axes, with steady pushes: 0 left
the funnel, 0 hull contacts. The check can fail: with a push eight times the declared one 9 of 2,052
left it, at sixteen times 332 did and 16 hulls touched. That is evidence for the construction, not
for the code to come: the implementation has to repeat it (section 12).

---

## 10. Fields, validation, memory and cost

| Struct | New | Validated |
|---|---|---|
| `Snapshot` | `sockets` | ids unique; owner_kind Contact, axis unit to 1e-6, tolerances > 0, slope in [0, 1], else `SocketOutOfRange` |
| `Agent` | `docking` | command is an enumerator; two locked in one socket: `SocketLockedTwice` |
| `Ability` | `turn_rate`, `turn_acceleration` | ≥ 0. 0 means "not to be turned": `CannotDock` |
| `Contact` | `acceleration`, `angular_acceleration` | finite, bounded |
| `Guidance` | `angular_velocity`, `socket`, `position`, `coast_acceleration`, `retreat_acceleration`, `retreat_time` | |
| `Memory` | `dock_count`, `docks`; version 7 | count ≤ max_agents |
| `Config` | `docking` | ranges in `settings.h`. None depends on dt: a host that never docks cannot be refused for them |
| `Limits` | `sockets`, `docking` | 0 without release B |
| `AgentDebug` | shoe against socket, retreat | |
| `GroupReport` | `unmatched` is used | |

New `Reason`, `Phase` and `Problem` values are at the end of their enums: no number of release A
changed. Not problems but reasons: socket not in the snapshot, owner missing, socket taken, two
agents committed to one socket (the second waits), staging too close.

**Determinism.** Same rules as release A: + − × ÷ and sqrt only, `turned()` by a series, order of
input irrelevant (sockets by ascending id, docks by ascending agent id), nothing accumulated but the
bias. `rebase()` moves the owner's remembered position and velocity.

**Hashes.** `hash(orders)` includes the new fields only for orders that have an orientation or the
kind `Approach`, so all order hashes of release A are what they were. State hashes changed with
memory_version 7.

**Sizes.** `Guidance` 488 bytes (was 376), `DockMemory` 416, `Memory` 367,672 (was 261,168).
Workspace + 128 per socket + 1,024 per docking agent; for a host without sockets unchanged. The four
seats of B02 with six candidates need 6.7 kB more.

**Cost.** Without sockets: a few comparisons per agent in validation and an empty branch per phase.
Measured with the interface alone, best of 20 alternating runs, GCC: 4.65 µs against 4.53 µs for 2
agents, 90.5 against 89.7 µs for 30, 2.446 against 2.435 ms for 256; the 30-drone benchmark flight
0.135 against 0.133 ms (single runs of it spread far more than that). With sockets **(P)**: a whole
`step()` with one drone in a corridor 54 µs at best, with four 167 µs, on a busy machine.

---

## 11. Parameters

`Config::docking`, defaults in `settings.h`:

| Field | Default | What it trades |
|---|---|---|
| `staging_gap` | 4.0 m | less is quicker, but below 3.42 m (B01) a Hold does not come to rest |
| `waiting_distance` | 4.0 m | room beyond the end of a retreat |
| `entry_position`, `entry_speed` | 0.25 m, 0.10 m/s | |
| `entry_angle`, `entry_rate` | 1°, 1°/s | the hull promise allows twice capture.angle at 1 m |
| `approach_brake_fraction` | 0.35 | of the planning acceleration; the rest is for disturbances |
| `position_gain`, `speed_gain` | 1 /s, 2 /s | damping 0.71 |
| `pilot_uncertainty` | 0.02 | of the contingency brake |
| `withdraw_speed` | 1.0 m/s | an unhurried way out |
| `latch_time` | 10 s | how far ahead the corridor must be free |
| `turn_time` | 20 s | before the next one may try |
| `turn_share` | 0.8 | of turn_rate that following the owner may use |
| `release_margin` | 1.0 m | more than the required gap, before `ReadyToRelease` |

`Socket`: funnel 0.10 m + 0.25 per m, approach_speed 0.5 m/s, motion_uncertainty 0.05 m/s², capture
0.05 m, 0.05 m/s, 1°, 0.5°/s, 0.5 s. A precession counts as uncertainty: 0.0032 rad/s² at 19.5 m is
0.062 m/s², more than the default. `MatchPolicy`: keep_price 5 s, empty_price 600 s, cruise_speed 4
m/s.

---

## 12. How B01 and B02 are flown and judged

**What the reference host gains.** An attitude loop (section 5) in the reference pilot; contacts
that turn; docked bodies that ride their socket exactly; the host side of the life cycle (commit,
latch on `ReadyToLatch`, release on `ReadyToRelease`); its own model of the `Approach` timeline in
`reference_model()`, written from `guidance.h` alone; and an independent checker.

**The checker** (`docking_check.h`) sees recorded truth at 60 Hz, the sockets and the host's
commands. It shares no code with the core and takes no word of `step()` for anything but the claim
"ready". For every physics step, with the swept distance of `clearance.h`:

1. agent and agent, both flying: gap of spheres ≥ 1 m. Agent and a docked one at another owner: the
   same.
2. agent and owner: gap ≥ 1 m to the proxy and to the spheres of the agents docked there; **or** the
   agent is or was, since it last was outside, committed to a socket of this owner, and at the
   step's ends and middle the shoe is in the funnel, |attitude error| ≤ capture.angle (1 + min(ξ,
   1)), and it closes no faster than min(approach_speed, sqrt(2 · 1.0 · max(ξ, 0))) + 0.10 m/s.
3. the hull box of a flying agent never touches the owner's hull (box or sphere) nor a docked hull:
   separating axes of the boxes, less the way both move in half a step.
4. at every tick reported `ReadyToLatch`, the four tolerances measured on the truth, and for
   hold_time before it.
5. two agents never in one corridor.
6. speed and acceleration limits, and continuity, as in A01.

It must be shown to fail: a trajectory moved 0.2 m sideways, one turned by 3° at contact, one that
closes at 1 m/s, two in one corridor.

**B01.** Owner sphere 10 m at the origin, v = (3,0,0), w = (0,0,0.1), socket 1 at (10,0,0), axis
(1,0,0), orientation turning body +z to −x. Drone (school limits, 0.3 rad/s, 0.5 rad/s²) from
(80,30,20) at rest. Pass: socket velocity (3,1,0) at t = 0 to 1e-12; ready within 60 s (prototype
31.75 to 33.9 s); checker clean; no tier 3 or 4; the host waits 5 s before it latches and ready
holds; locked 10 s; released on `ReadyToRelease`; shoe velocity at release equal to the socket's to
1e-9 m/s; then checker clean until outside. Then with orders cut at every tick from entry to latch,
each run 15 s on: no way out leaves the funnel or touches.

**B02.** The cassette, v = (3,0,0), w = (0,0,0.02), four required seats 1 to 4 that need trait 1.
Drones 11 to 16 start 40 to 80 m off; 12 is pinned to seat 2, 16 lacks trait 1. Seat 3 is
`Occupied` from the start. In order:

1. `assign()`: not feasible; seat 3 is missing with reason `Occupied`; 12 has seat 2 as `Pinned`; 16
   is `NotEligible`; no seat twice, no drone twice; the same answer for shuffled input.
2. The host commits these three pairs, and by its own decision the free eligible drone with the
   lowest id to seat 3. That one waits outside with `SocketTaken`, never nearer than S. Later calls
   of `assign()` name it as `Seat::agent` of seat 3 and still say not feasible.
3. The first drone to reach 0.10 m is cancelled before it is locked: outside within 10 s (prototype
   3.9 s), checker clean. The next `assign()` fills the seat again.
4. At 40 s seat 3 opens. `assign()` says feasible, and the waiting drone goes in without a new
   command.
5. Ready drones are locked. No later answer moves a locked one. At the end four are locked, two are
   left over with a reason, the required set is feasible, and the checker is clean throughout.

**Then JetSelect**: B01 and one cassette seat with rigid bodies through `examples/jetselect`, same
checker, same limits.

**Scenes that break weak designs**, each a test: w = 0.2 and 0.24; w = 0.3 (must refuse outside,
`SpinTooFast`); cassette about x at 0.14 (slow) and 0.16 (refuse); start on the far side,
(−80,30,20); four neighbours, own corridors and one shared; a vessel of 4 m sweeping the corridor at
entry and at contact; cancel at 10 cm, at 1 m, at the staging point; socket closed at contact and
reopened; socket gone at contact; owner gone at contact; lock while not ready; unlock without
asking; undock with two waiting; owner accelerating 0.05, 0.1 declared, 0.2 undeclared; latency 0 to
4 ticks; permuted input; `rebase()` in the corridor; save and restore in the corridor; regrouping in
the corridor; a seed-driven crowd (1 to 2 vessels, 1 to 8 drones, 200 flights).

---

## 13. Modules and integration

Internal headers have the contract of every function. **One owner per file**; five work packages
that touch no file of another:

| Package | Files | Does | Needs |
|---|---|---|---|
| 1 geometry | `core/src/socket.cpp`, `retreat.cpp`; `tests/test_socket.cpp`, `test_retreat.cpp` | where shoe and seat are; the certified way out | `path.h`, `turned()` |
| 2 approach | `core/src/approach.cpp`; `tests/test_approach.cpp` | one agent in a corridor: law, entry, choice, order | 1; `select.h`, `path.h`, `planning_limits.h` |
| 3 dock and integration | `core/src/dock.cpp`, `step.cpp`, `orders.cpp`, `giveway.cpp`, `planning_limits.cpp`, `preferred.cpp`, `diagnostics.cpp`, `validate.cpp`; `tests/test_dock.cpp`, `test_docking_surface.cpp` | life of a docking, turns, waiting; the calls in the pipeline | 1, 2 |
| 4 assign | `core/src/match.cpp`, `travel.cpp`, `roster.cpp`, `assign.cpp`; `tests/test_match.cpp`, `test_travel.cpp`, `test_assign.cpp` | the match | 1 (geometry only) |
| 5 host | `host/`: `pilot.*`, `simulator.*`, new `docking.*` (host side of the life cycle, scenes) and `docking_check.*`; `examples/jetselect/`; `tests/test_docking_flight.cpp`, `test_docking_check.cpp` | flies and judges | public headers only |

1, 4 and 5 can start at once, 2 with the headers of 1, 3 last. Public headers and `model.h` change
only by agreement of all.

**Edits to release A's files**, all in package 3, each without effect when `dock == npos`:

- `step.cpp`: the calls listed at the head of `dock.h`. `AgentView::dock = npos` for all first. Skip
  every call when there are neither sockets nor docks in the previous Memory. After
  `dock_targets()`, a guided agent with a dock and no plan yet gets `rest_velocity` from its target.
  Remove nothing else.
- `giveway.cpp`: an agent does not give way to the owner of its own docking.
- `planning_limits.cpp`: in the two derating conditions an `Approach` plan is treated like a `Hold`:
  its achieved acceleration says nothing about authority.
- `preferred.cpp`, `cruise_for`: for an agent with a dock the leg is `leg + riding` in place of the
  larger of the two; else it trails a turning staging point for ever at a speed equal to the point's
  own.
- `orders.cpp`: `approach_order()` and `dock_order()` after the order is made.
- `diagnostics.cpp`: `GroupReport::unmatched`; a member with a socket counts as arrived only while
  `ReadyToLatch`; the debug fields.
- `validate.cpp`: remove `refuse_docking` and its call. `Problem::NotImplemented` keeps its number.

**Done when**: no `FLIGHTWEAVE_STUB` is left; the cases tagged `[stub]` are replaced; orders and
decisions of the 35 pinned flights are the same bits; the time of `step()` without sockets is
measured again; B01 and B02 pass.

---

## 14. What the reviews found

Errors in the three designs that the judges or the prototype showed, and what became of them.

| Error | Now |
|---|---|
| Gate at S + 1.25 m cannot be reached | staging_gap 4.0 m, `StagingTooClose` |
| The spin limit was derived for one speed and does not hold at another | tested at entry, over every depth, at the speed to be flown |
| Certificate of a nominal state; no `keep`; fixed curvature | realised state; `keep` is a candidate; bow from the actual path |
| "Any other body is covered by the check" | not a body that turns later: assumption 5 |
| Checker trusted the body origin | it judges the shoe, the tilt, the closing speed and the hull |
| Proxy grows when the lock is acknowledged | the owner is grown before anyone goes near |
| Crew undocking: no way to say so, and an agent left alone in a socket | `ReadyToRelease`; an agent in a funnel is taken as Inside whatever the command |
| Optional seats outranked any flying time | `empty_price` |
| Keep price per agent moved: a newcomer displaced a committed agent for nothing | per broken pair |
| An occupied seat cancelled the agent waiting for it | it may keep it |
| The right to a corridor granted long before entry | the turn is only a place in the queue; the corridor is taken at entry |
| Release without naming the socket | `docking.socket` stays set |
| `reference()` for both the shoe and the origin | the origin, always |

Found while writing the interface: a rule `speed_gain · dt < 1` in `validate()` refused release A
hosts with a period of 0.5 s. The law limits the gain itself.

---

## 15. Known risks

1. **Conflicts under noise.** In 270 random flights of the prototype 4 had tier 3 or 4 ticks (23 in
   all): with noise on position and velocity a gap of 1.50 m is measured as 1.49. No sphere came
   nearer than 1.93 m to another in truth. Same as release A; not solved.
2. **Release at high spin.** w = 0.2 with two waiting: 5 conflict ticks after the release.
   `release_margin` was chosen for it and is not enough there.
3. **A long way round.** With slow turning (0.05 rad/s) and the socket on the far side a drone can
   chase the staging point for a minute. It arrives.
4. **The forecast is no proof** (assumption 5), and the time it looks ahead is a guess about the
   host's latch.
5. **The hull promise** is the host's and nobody checks it in flight. B01 touches at 2.96° of tilt,
   at 1.93° if the shoe is 5 cm too deep, at 0.89° if 10 cm **(E)**. A host with a tighter hull sets
   a smaller capture.angle.
6. **Compound owners** count as one sphere while in use. Long vessels lose the space beside them.
7. **Uncertainty is quadratic in time.** A socket deep inside a large keep-out needs a long way out:
   at 3.8 s 0.05 m/s² is 0.36 m of funnel, with the pilot's share 0.61 m. Twice the declared
   uncertainty made 3.6 % leave the funnel, four times 27 % **(E)**.
8. **Memory is 41 % larger** for every host, docking or not. Accepted: capacity is a compile-time
   choice.
9. **Many required seats, few agents**: the cause shown is one of several.

**Choices that belong to the product owner**, with the default taken: the funnel and tolerances
(B01's); 0.5 m/s approach speed; turn rate 0.3 rad/s and 0.5 rad/s² for the drone; latch_time 10 s
and turn_time 20 s; keep_price 5 s and empty_price 600 s; a pinned pair beats eligibility; a lock is
accepted when not ready; an occupied seat makes a required set infeasible.

---

## 16. What stays open for release C

Nothing here stands in the way of C02. Two payloads are two owners with sockets of their own. The
host-issued single-occupancy approach is `Socket::corridor` shared across owners, or the command
itself. A payload that is flown as one jetselect ship is an owner that accelerates: below
`motion_uncertainty` its crew may still dock and undock, above it they wait. Owners that are agents
(`Entity::Agent` in `Socket::owner_kind`) are reserved and refused.
