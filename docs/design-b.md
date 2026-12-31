# flightweave design record, release B

Release B: moving, turning sockets; staged approaches with a certified way out; a one-to-one match
of agents to sockets (acceptance B01 and B02). Release A is in [design.md](design.md), and
everything there holds unless this page says otherwise.

**Status of this document.** It is the design, and it is built: `step()` takes sockets, `assign()`
answers, B01 and B02 pass on the reference host ([acceptance.md](acceptance.md#b01-rotating-socket)).
Where the code turned out to need another rule than the first version of this page had, the page has
the rule of the code, and [section 14](#14-what-the-reviews-found) says what changed. What does not
work is in [section 15](#15-known-risks), first of all the flight listed there as a known failure.

**Where the numbers come from.** The core of sections 4 to 7 was written once as a throw-away
prototype inside a copy of `step()`, and flown against a 60 Hz point mass with a limited attitude
loop and a checker that reads only that truth. Figures marked **(P)** are from it. They are not
results of the code in this repository, and none of them is an acceptance result. Figures marked
**(E)** were measured by the authors of the three competing designs with other prototypes and not
repeated. Figures marked **(C)** were measured with the code
in this repository; unless it says module, with the whole of `step()` on the reference host.

**Revised once.** A later review found nine major and eight minor defects in the first version of
this page. The rules that answer them were flown in the prototype too, except where section 14 says
that they were not. All figures marked (P) are from that second state unless they say "before".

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
| Size of the owner | The library covers the docked agents itself, from the slot pose, and lets the owner grow when an agent is let in, at a moment when nobody's way of stopping lies inside the larger sphere | Growing the proxy at the moment of the lock (10 to 14.97 m) put agents nearby inside the keep-out at once **(E: 44 ticks)**; growing it at the commitment did the same to an escort at 16 m **(P: 57 ticks)** | "The host enlarges the proxy"; growing at the commitment |
| Waiting | On a sphere round the owner that does **not** turn with it, beyond where a retreat from **any** of its sockets ends | Turning places failed at high spin and stood where a retreat ends (deadlock at w = 0.1 rad/s) **(P)** | Waiting at a point further out on the axis |
| Letting go | `Phase::ReadyToRelease` says when the way out is clear of everybody, with 1 m to spare, and of the ways out granted before it on the same tick. It holds for the next snapshot | An agent that appears beside others without a certified way out breaks the induction: 273 conflict ticks in 3 flights **(P)**; two released together from seats 7 m apart came within 0.40 m **(P, before)** | Unlock at any time (still accepted, just not certified) |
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
5. `command = Withdraw` cancels. Outside the corridor it takes effect in the same tick. A drone with
   no group and no destination then gets a place beside the owner: where it is, or as far out as
   others wait if that is further.
6. To undock: `Withdraw` while still `Excluded`, wait for `Phase::ReadyToRelease`, then `Active` on
   the next tick. A grant holds for that one snapshot and lapses with it; a crew may be told to
   leave all at once, and is let go in an order that keeps their ways out clear of each other.

The library never latches, never decides on a match inside `step()`, never moves an agent to another
socket and never reports ready while a tolerance is not met. It cannot see hulls. The host promises
that a hull whose shoe is in the funnel, turned as ordered to within `capture.angle * (1 +
min(depth, 1 m) / 1 m)`, touches nothing fixed to the owner, **docked neighbours included**.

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
max(ξ, 0). Defaults 0.10 m and 0.25. It is an endless cone, so its axis must lead away from the
owner: a socket with s · n < 0 is refused with `AxisInward`, for this agent and not for the tick.
Before that rule a B01 socket with its axis turned round led the drone through the middle of the
owner to `ReadyToLatch`; now it stays 52.9 m away **(P)**.

| Pair | Region | Checks |
|---|---|---|
| agent and the owner of its socket | \|b − o\| ≥ S | release A: I at the owner's velocity, else F |
| the same | nearer than S | the shoe is in the funnel, attitude inside the envelope, and a certified way out exists (section 4.3). No I, F or N against this owner |
| agent and any other body: guided, uncontrolled, other contacts | everywhere | I, F and N as in release A, on the approach's own paths |
| agent in a corridor and an agent **locked** at the same owner | nearer than S | **none.** The locked one is part of the owner, whose sphere is the one body left out. Only the host's hull promise covers it: seats 7 m apart leave the spheres 0.4 m |
| two agents in two corridors of one owner | everywhere | I, F and N; 1.5 m between the spheres |

**Speeds inside.** Closing at most `approach_speed` (0.5 m/s), and never more than u(ξ) = sqrt(2 B ξ
+ g²) − g with B = 0.35 · 1.8 = 0.63 m/s² and g = B / k = 0.63 m/s: 0.32 m/s at 0.4 m, 0.09 m/s at
0.1 m, falling exponentially at the end. On the way out the retreat may use the whole contingency
brake.

**The owner's size.** With reach(j, a) = |seat of a in socket j| + radius of a, who **counts** is an
agent locked in j, one in the corridor of j, and the one that has the turn for j and has been
*cleared*. A commitment does not count, however long it stands. Three sizes follow:

| Size | Covers | Used for |
|---|---|---|
| `grown_radius` | proxy and reach of everybody who counts | everybody who has no dock at this owner |
| `seen_radius` | the same without the agent itself | an agent with a dock while it is outside. Its own entry must not put it in conflict |
| `full_radius` | `seen_radius` and its own reach in every *other* socket, filled or not | S and the staging point only, so neither moves when a neighbour is latched |

An agent that is merely committed to the socket another one is flying into changes none of them. At
the cassette all three are 15.0 m: a docked neighbour reaches 10.47 + 3.3 = 13.8 m. A compound owner
whose size is more than its proxy counts as one sphere; two drones beside a large flat vessel are
then kept further out than they need be (risk 6).

**When it grows** (`ask_for_room` in `dock.h`). After every agent's contingency for this tick is
known and before anybody decides, the agent with the turn is cleared if nobody's contingency comes
nearer than the required gap to the sphere as it would become, and no S of an agent in a corridor
would move. Then everybody's remaining plan is as good against the larger owner as it was against
the smaller, and the induction of release A goes on. Otherwise it waits on station,
`OwnerCrowded`, and names who is in the way. One without a goal is not moved, only named; the turn
passes on as in section 7.

**The room a docking needs** (`room.h`). It is more than the grown sphere: also the way from the
seat to the staging point, and everything the drone flies if orders stop on it. At an owner that
turns that is not the axis. The drone leaves along it, keeps the speed the turning gave it, and ends
beside the place where the axis is by then: 16 m from it at the cassette with 0.1 rad/s. A way is
seven points with the radius of the drone and the required gap round them.

Room is needed by the agent that has the turn and has passed its entry test, by one in a corridor,
and by one that is locked with command `Withdraw`. The entry test is made 5 s, at its top speed,
before the waiting distance, so that nobody is moved for a drone that could not come in. On the tick
on which one is latched the next one has the turn, so nobody goes back between two dockings in a
row.

Whoever is guided, has a goal and no docking, and whose **station** lies in that room, is led out of
all of it, `MakingRoom`: a preference like release A's `give_way`, never a permission. Every order
it gets is certified like any other. The limiting body is the drone that docks, or the owner if only
its size is in question.

- **Where to.** The nearest place that is out of every room, clear of the others and of their
  stations, along up to 28 fixed directions and straight away from the owner and from each way.
  Sideways is mostly shorter than outward.
- **A station that turns with the owner** gets a place that turns with it, at the velocity of the
  place, and no further from the spin axis than the agent can ride (`station_share`). One that does
  not turn gets out of all the way sweeps in a turn, one that passes out of what it sweeps in 10 s.
- **Seen as it is judged.** Against a member that rides with a turning owner a plan is looked at along
  the straight line the member flies now, for the whole anticipation time. On the trailing side that
  line leads into the axis although the arc does not, so the place has to be clear of the line too.
- **The way out of a locked drone** is the one `grant_releases` looks at, with the margin that asks
  for (`way_if_let_go`): release margin, the pilot's error and lag, and what the member's own arrival
  tolerance leaves. With less, the member stood where it had been sent and the release was refused.
- **It goes round the owner, not past it**: no passing side is held against an owner at rest in its
  frame. With the side it stood on held against it, one escort did not move at all.
- **No flicker.** The place is kept in Memory (`room_owner`, `room_turns`, `room_offset`). It stays
  while it lacks less than 0.5 m, and is left only for one that is 1.6 m nearer to the station.
- **Who cannot leave** is named by the waiting drone, `OwnerCrowded` and `limiting_id`: a body that
  is not guided, has no authority, has no goal, or for which there is no place. It is named from the
  waiting distance on, and as long as the drone rests after it has stepped back for it.
- **Beside an owner at which nobody goes in or out** only its size counts, with 0.5 m to spare in
  place of the comfort margin: a slot that can be held is held.

Before, an escort was led straight outward and out of the sphere alone. From a slot near the axis
that is to the front of the staging point, and beside a turning owner its target turned while its
velocity was that of another point, so it never got there. 32 of the 84 cases of the review did not
get ready in 600 s; now all do **(C)**. Flown besides, with the checker of the review: 3,514 flights
with two escorts, a ring of six, weak escorts, a formation that moves, drifts or circles; slots at
12 to 30 m; 0 to 0.15 rad/s about three axes. 7,028 of 7,028 drones latched (before: 4,001), no
conflict tick, no rule broken, least gap between two drones 1.98 m. 4,813 of 5,880 escorts were led
out, none twice; 6 changed their place more than twice. 93 were not at their slot at the end, all in
the formation that circles. Not flown are 126 cases in which the escort could not hold its slot
alone.

**(P)** Three passers-by at 15 to 16 m, and an agent of radius 6 m committed while another is in the
corridor: 0 conflict ticks. An agent without a goal at 16 m that never leaves: the docking waits and
names it; it goes in 25 s after the other one has gone.

---

## 4. In the corridor

### 4.1 Staging

The staging point is the point on the axis where the body origin is full_radius + radius +
`staging_gap` from the centre: 17.3 m in B01 (ξ = 5.63 m), 22.3 m at the cassette (ξ = 13.7 m). It
moves with V + w × r and the agent holds on it with release A's `Hold`, the control point being the
body origin so that turning does not move it.

Staying there takes |w|² r of acceleration and |w| r of speed. If either is more than
`station_share` (0.7) of what the agent has, the docking is refused with `SpinTooFast` before it
gets a turn. **(P)** With a share of 0.75 the drone still arrived, after 51 s; with 0.865 a weak one
did, after 73.6 s, and the ordinary one did not; from 1.05 on nobody does.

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

**When somebody is in the way** (`take_clearest`, contract at `select_dock`). A certificate says what
happens if the orders stop. It does not say which way is clear while they come. So when every plan
leads into somebody (tier 3 or 4; for an agent also tier 1, "no clean stop": at rest with the owner
the drone would be carried into it), or when what the best plan leads to comes too near although the
plan does not, the ways are compared by what each really gives: go on in, stay, leave; for one that
is leaving also leave slowly, and turn round. Each is followed from where the body is, for as long as
leaving takes, the brake at its end and traffic_dwell included, against every contact and every
agent nobody guides, and against the guided ones too once the invariant is lost or one of them is
what the best plan meets. A way begins with the speed the body has: one that has just turned round
does not stop on the spot. An agent without a goal is taken to stay beside the owner, as it does
(its intent), and not to stand still in space, as its plan says. What is left of the last plan is
compared too. First those that keep the required gap,
then certified before uncertified, then the first; if none keeps it, the one that keeps most. The
status is `UnavoidableConflict` while the plan leads into the body, because if orders stopped the
drone would go there. The rule before asked only whether a body was forecast in the corridor, and
only of a drone that had no certified plan: called back, it flew its certified way out in front of a
body that crossed.

**What a way out is worth** (`dodge.h`). A way out ends in a brake beside the owner. Followed to that
end and no further, every one of them leads in front of a body that comes over the owner, so staying
in the socket looked no worse, and the drone was run over there. But one that has left S on a plain
plan is an ordinary agent, and goes on from there. So a way out counts by itself if it keeps the gap
to the end; else up to where the agent leaves the corridor, and from there on by the best of 105 plain
manoeuvres: brake, or 4, 8, 16 or 32 m straight in one of 13 directions at one of two speeds, each
followed for 100 s against every body nobody guides. A dodge is flown by ordinary selection and not by
that manoeuvre, so it counts as certain only with 1 m to spare (`dodge_margin`). Outside, `refuge()`
sends the agent where its best manoeuvre ends, for as long as something comes over it or its station:
release A's stand-off is the nearest point clear of the track, and beside an owner that is often on
the other side of it, or in it. Nothing here enters a certificate.

What did not work on the way to this **(C)**: crediting the dodge from S on, although on a turning
owner the plan is not a plain brake there and the agent has to follow the axis for one or two seconds
more (2.2 m of overlap); a dodge without the metre to spare; letting one that is outside S again turn
round into the corridor (it met its own owner).

These go with it, each because flights failed without it **(C)**:

- *Outside S it is an ordinary agent at once*, when its last plan was plain, and goes round what
  comes instead of hovering at the edge. If the way on out is clear until it ends, that is flown.
- *One that has fled does not turn round* unless it would be in time (`has_fled`): it stops, goes in
  again and is called back anywhere on that way, and must still have a place to wait.
- *A kept plan is not flown by being kept* (`stay_if_clear`). New plans allow for a late pilot
  (section 9), `keep` does not. Near a body `keep` won tick after tick until the drone had left its
  seat, and with its late thrust it came too near. If going on in or staying is clear for the whole
  passage of the body, that is taken. When the pilot has flown it off the kept plan, new plans are
  asked for the required gap alone; so they are for an ordinary agent beside a corridor whose best
  plan is a conflict (`select()`). One had stood 2.4 m from a drone in its corridor, with no plan
  that left room for a late pilot as well, and let a body pass 0.29 m from it.
- *A sound plan gives way only to a sound one.* A drone that was ready began to leave because a body
  was to come over its place. Then its way out looked 6 mm too near to that body, and it was compared
  with staying, but only for as long as leaving takes; the body came after that. It went back in and
  was run over, in 42 of 12,000 random crossings, down to 3.6 m of overlap. The merge of the repairs
  had brought that in. Inside, a plan of tier 0 is now left only for one that is certified and keeps
  the gap for as long as anything is foreseen, 100 s.
- *Who slows down is still there* (`go_on_in`). Inside, if staying meets somebody who comes through
  and going on in does not, it goes on in, on a certified way out below tier 3. The same if what has
  won is to leave because of that body: out of a socket nobody comes near, in front of somebody.
- *It leaves while it can* (`leave_in_time`). A body that comes slowly along the way out closes it
  long before it is at the socket, and the forecast for the corridor looks only as far as the latch.
  A drone that was ready and not latched sat there until nothing was left to do. The other way round,
  one left at once because of a body still 8 s away, into another one that was just passing. So for
  whoever would be met in there the way out is looked at as it is now, and as it is after waiting 1
  to 60 s more: it leaves if it could not later, and waits if it could. Once it leaves for that it
  goes on leaving, as long as that is worth more than to be there when he comes: a drone that asked
  anew every tick went to and fro until no way was open, and one turned round half way out for 1 cm.
- *Called back and staying, it stops first*, as hard as if it left. It took its time before, and came
  deeper into the clearance of its owner than `docking.h` says.
- *A conflict is not met with a brake that is only believed to be weak* (`select()`, for everybody as
  soon as there are sockets). Lost orders look like missing thrust, and the estimate of release A
  (`Memory::authority_scale`) falls to a quarter. If every plan with it is a conflict, plans with what
  `Ability` declares are tried as well, and the better one is flown. Inside a corridor nothing changed:
  an `Approach` order is not judged by the acceleration achieved, so the estimate hardly falls there.
- *Turned in again, it stops first.* A late pilot swings past what it is asked for by a share of the
  whole change, so 3 m/s out was followed by more than the approach speed in.

Tier 1, the guided drones and the true place came last **(C)**. A drone that had fled stood 2 m
beside the axis, with an idle drone on the other side. Every plan was "no clean stop", which counted
as good enough, and the ways were followed from the axis, so that the way back to it seemed to come
no nearer. It went back at 3 m/s and the two overlapped by 1.85 m. Beginning at tier 1 cured that
flight; of 432 hand-built cases like it 378 still came nearer than 1 m, and 54 with all three
(0.38 m at the least), all where the owner carries the corridor towards the other at 0.3 m/s, the
fastest flown.

*What the allowance costs.* Beside an idle, guided drone `keep` is flown for the same reason as near
a body, and the drone backs out and comes in again. Two rules that go on instead were tried in 6,000
flights. One asked for the gap of the prompt and of the late way out, with the true direction of the
lag: 49 fewer were still waiting at the end, but two drones met (-0.41 m) and there were 35 % more
conflict ticks. The other asked for no less room than the kept plan has: no violation, 1 fewer
waiting, 11 % more conflict ticks. Neither is in the code.

*What going on in costs.* If the orders stop as well while a body crosses, nobody is there to avoid
it (assumption 5 of section 9), and one that has gone on in is more often in the way. In 1,200 random
crossings, cut off at every second tick, 6.56 % of the cut-offs ended too near with that rule and
6.28 % without it; with the code before the repairs 5.05 %. It is kept because it saves a flight in
which every order arrives: without it a body passes 0.16 m from a drone that had slowed down in front
of it (seed 602 of the wide crowd). A wider rule, that went on in although its own way out was not
certified, had been taken out before: it cured the same scenes 3c and made one cut-off in twenty more
end too near.

### 4.3 The way out, and its certificate (`retreat.h`)

    orders in flight | commit, dt | coast ac, Tc | retreat A, T | brake at b to V | V for ever

Tc = one grace tick. **What is certified is what is ordered**: these stages are the fields of the
`Approach` order, and `reference()` of it is this path. A body that answers late is covered against
the owner by certifying a second path, whose retreat begins `response_time` later. It is not in the
order; against the *other* agents a new plan keeps `late_by()` more than the required gap (section 9).
From 0.5 s of declared response on B01 is refused, `NoWayOut` **(P)**; up to 0.45 s it is not.

ac = w × (w × r) keeps the body turning with the owner while
nobody knows yet that orders have stopped. A is one constant acceleration, at most `retreat_push`:
the smaller of the contingency brake and what the body can accelerate with in every direction, axis
limits and authority included (1.7 m/s² for the drone of B01). Only the brake at the end, which is
against the motion all the time, counts on the contingency brake. It leaves along the axis and leads
its turning; its size is found from a
quadratic, with five leads tried and the one with most room taken. If the body would be faster than
its planning speed on it, the same lead is tried with less push, three times at most, and one that
stays below is preferred. T ends where the path is outside
S for good. **It must retreat along the axis**: at B01's contact the seat moves at 1.17 m/s
sideways, and stopping relative to the owner's centre would let the socket's neighbourhood run into
the shoe.

In every interval between two nodes the body is outside S + growth, or its shoe is in the funnel,
with room to spare for

- growth(t) = slip + drift · t + uncertainty · t²/2: what the owner's motion and the pilot may be
  wrong by; slip and drift are 0 unless ticks were lost (below),
- the bow of the true path from its chord, from the actual accelerations and spin,
- the present attitude error times |c|.

`check_retreat` in `retreat.h` has the formulas. Two things there are easy to get wrong. "Outside a
sphere" is not convex, so the distance of the chord is measured and not that of its ends. The funnel
has a kink at depth 0 and is convex on either side of it only. A first version that judged nodes one
by one missed both, by millimetres. Judged by intervals the same flights are certified, with the
same times, except the cassette about x at 0.15 rad/s, which is now refused.

**Orders that were lost** (`ApproachHead`). A release A pilot holds its velocity when nothing new
comes, so release A counts periods without an order as zero. A pilot with an `Approach` order flies
its coast and then its retreat. The head of the next plan, the remainder and the bias therefore take
what that order says for such periods. Three things about that were wrong at first, and each let a
certified agent leave both regions **(C)**:

- The order was read off `approach_head()` after the new coast and retreat had been written over the
  old ones. It is read off the certified path, and `approach_schedule()` puts the same path into the
  schedule. **`step()` has to call it after `commit_plan()` of every `Approach` order.**
- An old order brakes from the velocity *it* has reached, not from the body's. What the body was
  pushed to besides stays: 0.08 m/s, 0.25 m at the end. The head follows the order; what it is off
  by now is `drift`, because a pilot may also take it off.
- A period with two stages in it is flown as their mean: at most A dt²/3 off, `slip`.

**`brake` and `keep` as orders** (table at `approach_order`). `brake`, "leave now", is a plan like
the others: the first period of the retreat is its committed acceleration, commit_time = dt, and a
coast and a new retreat follow. `keep` commits nothing: commit_time 0, valid until the plan it keeps
ran out, or this tick if that is past.

Worst cases **(P)**: B01 is inside S for at most 1.85 s after the last order, the cassette 4.05 s,
top speed relative to the centre 6.4 m/s. The way out ends at about twice the depth of S.

**Tried to break it (C).** `tests/retreat_property.cpp`, a program of its own, against densely
sampled truth, with everything used up that the certificate allows for:

| What | Judged | Left both regions |
|---|---|---|
| Single plans; random owners, spins, arms, axes, abilities, latencies | 40,000 situations, 30,202 certified, 538,800 flights | 0; nearest to the limit under 1 µm |
| Whole approaches, orders cut at random, no tick lost | 2,500 flights, 216,201 cuts | 0 |
| 15 % and 25 % of the ticks lost | 5,000 flights, 801,495 cuts | 0 |
| 40 %, 55 % and 75 % lost | 7,500 flights, 948,381 cuts | 0; 8,609 of 6.7 million plans say themselves that they are not certified, and are not judged |

It can fail: told less uncertainty, no tilt, a prompt pilot, no spin, a wider funnel or a stronger
brake than there is, it finds flights that leave, each time; so it does when the pilot is pushed 1.1
times as hard as declared, or answers 0.3 s later. These runs are tests too, in smaller numbers.

**Unequal thrust and brake (C).** Until 31 December 2026 the retreat counted on the brake as push. The
bodies of these programs now accelerate with 1 to 1/6 of their brake, and two more beliefs, brake as
push and a pilot that errs no more when it brakes, have to be found out. Flown again so:

| What | Judged | Left both regions | The old code, the same seeds |
|---|---|---|---|
| Single plans | 400,000 situations, 221,773 certified, 3,957,171 flights | 0 | 1,532,231 of 2,728,419 (in 200,000 situations) |
| Whole approaches, thrust as brake | 5,000 flights, 401,091 cuts | 0 | 0 |
| Whole approaches, 1 to 1/6 of the brake, axis limits, authority | 5,000 flights, 399,051 cuts | 0 | 2,574 flights, 5.8 m too far |
| The same with 25 % of the ticks lost | 5,000 flights, 1,123,194 cuts | 1, 6 cm, on a plan that says itself it is not certified | 2,188 flights |
| B01 and the cassette on the host, orders cut at every tick | 600 flights, 262,436 cuts | 0 | 14,558 of 68,444 cuts |

One more fault was found on the way. A plain plan was checked for a brake on time and for the latest
one, and one in between came up to 2 mm too near, 3 times in 1,986,570 flights. Every plan is now
checked for those in between.

Not covered: an order that is already flying when the orders stop is taken to be flown without
delay; only the last one is certified for a late pilot.

### 4.4 Entry (`entry_test`, `corridor_forecast`)

Let in only if, at once: on station within 0.25 m and 0.10 m/s; turned to within 1° and 1°/s; nobody
else in the corridor; the owner has been allowed to grow (section 3); a certified way out exists
**at these depths**: every 0.1 m to 1 m, every 0.5 m from there to the depth of S, and that one, at
this approach speed, or half, or a quarter, or up to two steps between the first of these that
passes and the one before it; no body is forecast to come through until latch_time
after arrival; and the first plan is tier 0. Between those depths nothing is shown. It is a filter
that turns a socket nobody could leave into a *refusal outside* (`NoWayOut`); what makes the flight
safe is the certificate of every tick.

The forecast watches other contacts and agents that are **not guided**. A guided one is met by I, F
and N, and gives way.

Cost **(P)**: about 1.1 ms per agent, once or twice in a turn; the average tick is unchanged.
**(C)**: 0.22 ms in the median, 0.98 ms at most, over 150 random sockets.

Limits found **(P)**: B01's sphere up to w = 0.24 rad/s (turn_share · turn_rate), the cassette
turning about its x axis up to 0.135 rad/s, there at a lowered approach speed (ready after 124 s,
not 44). At 0.14 rad/s it is refused; the first version let it in, because its eight depths left out
those at which there was no way out. **(C)**: at 0.14 rad/s it is let in at a quarter of the speed
and arrives; orders cut at each of 2,261 ticks, none left both regions. At 0.145 it is refused. With
the steps between, it goes in at 0.19 m/s from 0.13 on, ready after 89 s; at 0.12 at 0.38 m/s, 53 s.
The prototype took half at 0.13, 70 s.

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
socket and no reason against it (list in `dock.h`, `resolve_docks`). "The turn" is `front`: at most
one agent per corridor has it (section 7).

| From | Event | To | Order, phase, reason |
|---|---|---|---|
| none | command Approach | Transit | `Hold`/`Velocity` to the waiting or staging point, `Staging` |
| Transit | next for the corridor (`front`) and on station | Staged | `Hold`, `Align` |
| Transit | not next | Transit | waits, `Waiting`: `SocketTaken`, `CorridorTaken` |
| Staged | off station (pushed, gave way) | Transit | `Staging`; keeps its turn, and its clock runs on |
| Staged | aligned, entry tests pass | Inside | `Approach`, `FinalApproach` |
| Staged | a test fails | Staged | `Waiting`: `Aligning` (status Valid), `CorridorTaken`, `OwnerCrowded`, `CorridorSwept`; the last two name who |
| Transit, Staged | has the turn, and for turn_time came no nearer to the staging point or could not enter; somebody else at this owner wants in | Transit, stepped back | goes to a waiting place with the reason it had, else `Stalled`; no turn for turn_time |
| Transit | the same, nobody else there | Transit, stepped back | after 3 turn_time. On station it keeps the turn |
| Transit, Staged | Withdraw, None, or another socket named | none (or Transit for the other one) | ordinary agent in the same tick |
| Transit, Staged | locked by the host | none | order `None` |
| Transit, Staged | socket or owner gone, or its track too old | Transit | `MissingTarget`, `SocketMissing`; release A's order without a goal |
| Transit, Staged | socket Occupied, Closed or locked by another | Transit | waits outside, `SocketTaken`. The match stands |
| Transit, Staged | it may not dock here: `CannotDock`, `AxisInward`, `SpinTooFast`, `StagingTooClose`; or not now: `OwnerManoeuvring` | Transit | waits outside, `Waiting` with that reason. All but the last also lose the turn |
| Inside | 95 % of the tolerance for the position and 80 % of the others for hold_time, counted from the second tick in them | Inside | `ReadyToLatch`, for as long as it stays true |
| Inside | tolerance lost after ready | Inside | `FinalApproach` again; the hold time starts anew |
| Inside | Withdraw, None, or another socket named, **at any depth** | Leaving | `Withdraw`, `Withdrawing` |
| Inside | no nearer to the socket for turn_time, and neither ready nor within the tolerances | Leaving, stepped back | `Withdraw`, `Stalled`. It does not turn round on the way out |
| Inside | socket Occupied, Closed, taken; owner accelerates too much; spins up; turn ability lost | Leaving | `Withdraw` with that reason |
| Inside | socket gone, moved in the owner's axes (tolerance below), or owner gone or its track too old | Leaving | leaves by the remembered socket and owner, `SocketMissing` |
| Inside, nearer than S | a body forecast through the corridor | Inside | `preferred`, `nudge`, `coast` drop to tier 2: a certified leave wins, `CorridorSwept` |
| Inside, outside S | the same | Leaving | gives the corridor up, `CorridorSwept`; with a plain plan an ordinary agent from the next tick on |
| Inside, just come out of S on its way further out | going in again it might not be in time to wait | Leaving | `CorridorSwept`; no turning round, enters again as everybody does |
| Inside, Leaving | the best plan leads into somebody, or what it leads to does | unchanged | the way with most room: on in, stay or out; `UnavoidableConflict` naming it (section 4.2) |
| Leaving, outside S with a plain plan | the same | Transit | ordinary agent on the same tick, goes round |
| Inside | out of the funnel, or beyond the attitude envelope nearer than S | Leaving | `OffApproach` |
| Leaving | wanted again, not stepped back, depth ≥ 1 m, well inside the funnel, aligned | Inside | `FinalApproach` |
| Leaving | outside: the plain brake is certified | none, or Transit if still Approach | ordinary agent; back of the queue |
| Inside, Leaving | locked by the host, **ready or not** | none | order `None`; it counted already, so nothing jumps |
| Transit, Staged | locked by the host without having been let in | none | order `None`; the owner grows on that tick, over whoever is there: the host's doing |
| Inside, Leaving | not in the snapshot | none | as in release A |
| Inside, Leaving | not guided any more (`Uncontrolled`, no authority) | Leaving | order `None`, `NotGuided` or `ControlLost` as in release A; when control comes back it is taken up from where it is |
| Leaving, not guided | outside S and not on its way back | none, or Transit if still Approach | the corridor is free again |
| Leaving, not guided | stays inside S | Leaving | keeps the corridor; who waits names it. To tow it out or to lock it is up to the host |
| any | its group or slot changes | unchanged | the slot is not used until the docking ends; then the new one |
| any | tick rejected, orders late | unchanged | the pilot flies the order: after expiry it leaves |
| Transit | has the turn, 5 s before the waiting distance, and the entry test fails | Transit, stepped back | `Waiting`, `NoWayOut` |
| locked (no stage) | command Withdraw | none | order `None`; `ReadyToRelease` on the ticks on which the way out is clear, else the reason why not (section 7) |
| none, Transit, Staged | Active, shoe in the funnel of the socket it names, nearer than S for the owner as it is now (its proxy and who is locked in it); any command | Inside | wanted: as above; else Leaving in the same tick |

In the last row the owner does not yet count as large as this agent would make it. Between the two
distances an ordinary agent may be, with a plan of its own, and must not be taken into a corridor.

`tests/test_dock.cpp` has a test for every row, through `step()`.

After a rejected tick or a missed one the agent may be on its way out when the next order comes.
That order starts from where it is; `Inside` continues inwards if it is still in the funnel.

**When a socket has moved.** Its pose is compared with the one at entry: another owner, position off
by more than 0.01 · capture.position, or axis or orientation by more than 0.01 · capture.angle, with
q and −q the same. Less is rounding and ignored. Corridor, approach speed, funnel, the funnel's end
and motion_uncertainty stay those of the entry until the agent is out; state and capture tolerances
count as the snapshot has them. Compared bit for bit, a pose that jittered by 1e-15 m turned the
drone back 483 times in 200 s; now it is ready after 31.75 s **(P)**.

At release the body has the velocity of its seat, V + w × R s, and the shoe that of the socket: the
departing point keeps its tangential velocity because nobody changes it.

---

## 7. Turns, waiting and deadlock

- **Corridor.** One per socket, or one per value of `Socket::corridor`. One agent is in it at a
  time, until it is locked or outside. Neighbours whose spheres would come nearer than 1.5 m when
  docked side by side must share one: at the cassette, seats 10 m and 11.1 m apart have 3.4 m
  between them and need not.
- **Who is next.** Higher `Agent::priority`, then longer waiting, then lower id. Only the next one
  goes to the staging point. Those behind it name the one that has the corridor or goes first.
- **How long a turn lasts.** It is counted from the moment it is given, whatever the stage.
  `turn_best` is the nearest the agent has been to its staging point; without progress for
  `turn_time` the turn is over. Once it has been on station nothing sets the clock back, so
  flickering between Transit and Staged does not. In the corridor the same clock runs on the depth.
- **Where the others wait.** At rest relative to the owner's centre on a sphere of radius E + own
  radius + largest radius + 1.5 + `waiting_distance`, in the direction they came from, each rank a
  berth (2 · largest radius + 3.5 m) further out. E is the largest |s + n x|, x = max(ξ_staging,
  2 ξ(S)), over **every** socket of that owner and every agent bound for it. B01: 29.5 m. That is
  beyond the end of any retreat there (which gathers speed up to S and needs as much again to
  stop), also from a deep seat on another side.
- **Occupied by something else** (`Occupied`, `Closed`): the agent waits outside as above; if it is
  inside it leaves. The host reopens the socket and it resumes, without a new command.
- **Another body in the corridor.** Forecast before entry until latch_time after arrival. A body
  that turns into the corridor later is met by leaving, as far as there is time (section 9).

- **Letting a crew go** (`grant_releases`). Those that are locked with command `Withdraw` are asked
  about in order of priority, then id, when all orders are made. One is refused while somebody is in
  its corridor or was granted a shared one on this tick, while its way out is not certified, or
  while that comes nearer than required gap + `release_margin` to anybody's published plan. The way
  out of one that is granted counts as a body for the next. So the host may let go all of the
  granted, or any of them. Nothing is remembered: a grant that is not used by the next snapshot has
  lapsed, and is asked for afresh. One that is granted and never let go keeps those behind it
  waiting; the host takes its command back.
  **One that is not granted says why:** `SocketMissing`; `AxisInward`; `CorridorTaken` and who has
  it; `CorridorSwept` and the body its way out comes too near to; `NoWayOut` if there is none with
  nobody about. Its way out is measured by who is locked at that owner without it, not by its own
  reach in sockets it does not use. That was asked before and was not necessary: at the cassette an
  agent 27 m from the centre kept the fifth of a crew in for ever, and nothing said so. Of 240 crews
  with somebody beside them none is held up now.

**What can hold a corridor.** Inside corridors no one waits for anyone outside, and every way out is
certified against those who wait. What is left:

| Who | Ends by |
|---|---|
| ready, and the host does not latch | the host; it sees `ReadyToLatch` |
| has the turn and does not arrive, or arrives and cannot enter | stepping back after turn_time |
| in the corridor and comes no nearer | backing out after turn_time, `Stalled` |
| not guided, drifting out | leaving S |
| not guided, and stays inside S | the host; it is named to whoever waits |
| shares the corridor and undocks | leaving S |

Who steps back waits at least turn_time and joins at the back. That is rotation of turns, not a
proof: a set of sockets where nobody can enter stays waiting and says why, agent by agent.

Measured **(P)**: four neighbours with corridors of their own all locked in 56 to 61 s for w = −0.15
to 0.2 rad/s; the same four through one corridor in 173 to 174 s. 660 random flights with 1 to 8
drones and cancels, undocks, noise and latency: 1,522 of 1,527 docked within their time (before:
1,517). Of the other five two were in their final approach, two circled a turning owner in search of
a staging point that lies inside release A's comfort distance from it, and one waited behind one of
these (risk 10).

Two crew members 7 m apart that share a corridor and undock on one tick: the second is let go after
16.6 s, 0 conflicts (before: 69 and 68 ticks, least gap 0.40 m). Four from the cassette with
corridors of their own: all on the first tick, least gap 2.72 m; through one corridor: 12 s apart.

---

## 8. `assign()`

A pure function: the snapshot, what the last `step()` returned, a policy; out come matches and seats
with reasons. It changes nothing; the host commits what it likes of the answer. Module by module:
`roster.h`, `travel.h`, `match.h`.

**Objective**, in this order:

1. as many **open required** seats filled as possible (each empty one costs 2^52);
2. as few agents as possible taken from a seat that is shut (each costs 2^42);
3. the least sum, in whole milliseconds, of arrival estimate + `PairCost::seconds` per filled seat,
   `keep_price` (5 s) per committed pair broken, `empty_price` (600 s) per optional seat left empty;
4. of all matches with that sum, the lexicographically smallest list of agent ids by ascending
   socket id.

Two matches differ in time by less than 2^40, so each price is out of reach of the ones below it.
Optional seats do not outrank time: an optional seat nobody can reach within 600 s stays empty.

**How the keep price gets into a linear cost.** cost(s, a) = t + pair + (committed ? 0 : keep),
price of an empty optional seat = empty + keep. Every seat then pays keep unless it holds the agent
committed to it: a constant plus keep per broken pair.

**Continuity.** A new match wins only if it saves more than 5 s per pair it breaks: two agents trade
seats only for more than 10 s. An agent in a corridor is never moved. Flown (`test_assign.cpp`, 24
flights of six drones to four seats of the cassette under release A's `step()`, w = 0, 0.02 and
0.05, `assign()` on every coordination tick, the host doing at once what it says, noise of 0.3 and 1
m and m/s on every coordinate it sees): no match changed. Without a keep price they change hundreds
of times.

**Settled before the match**, seat by seat, and never moved by it: the agent **locked** in it, else
the one **in its corridor**, else the one **pinned** to it, and of several of one kind the lowest
id. In the corridor means stage Inside or Leaving with command `Approach` for that seat still: one
that is backing out to try again is not sent elsewhere. A pinned pair is kept whatever it costs and
even if the traits do not fit: the host said so. Who had one of the last two claims and lost the
seat gets `PinUnusable` (also if the pinned socket is missing), or `SeatLost`, and takes part in the
match for the other seats. The same words are in `assign.h`, `docking.h` and `roster.h`.

**Shut.** A seat that is Occupied or Closed is offered to nobody new. The agent committed to it (of
several the lowest id that may have it) keeps it and waits outside, unless an open **required**
seat would stay empty without it. It is never moved to an optional one, however near. The seat is
`missing` all the same if it is required. Before, an optional seat 13 s nearer took it.

**Infeasible.** `feasible` is true only if every required seat is open and matched, or locked.
Otherwise the answer is still the best match, `Seat::missing` marks the empty ones, and `in_cause`
marks a least cause for the lowest one with `TooFewAgents`: the smallest set of seats holding it
that is closed under "the agents who could sit here sit there", n seats and the n − 1 agents that
are all they can have (Hall).

**What it does not know.** `assign()` plans no way out, so an agent that `step()` refuses with
`NoWayOut` is still the best match for that socket and stays there while another one may be free. The
host says so with a `PairCost` of infinity (`assign.h`). It is not done for the host: Memory holds one
refusal, of the socket the agent is at. With several that refuse it the agent would go from one to the
next and back.

**The estimate** is for one agent flying **alone**: round the owner's keep-out, with release A's
ramp, cruise, brake and exponential end; turning if that takes longer; the corridor; the hold time.
The speed the drone may enter with counts only for one that is at the gate already. It was asked of
the one committed to a socket on all its way there, so its own socket looked 10 to 60 s further than
the one next to it, and asked every second it went to and fro without end.
With company it is a lower estimate: queues and traffic are not in it, and the field is called
`arrival_alone` for that reason. It decides matches, never "ready". Against lone flights of release
A's `step()` to where the staging point of B01 is, 14 for each figure, 4 m/s: mean error 0.47 s, 1.2
s at worst, beside an owner that does not turn; 0.93 s and 2.2 s at 0.02 rad/s. **From 0.05 rad/s on
it is far off**: 9 to 15 s too early on average, 84 s at worst, because `step()` as it is loses time
at a slot that turns with a body (it reports the goal inside the keep-out, or is blocked, for up to a
minute). The corridor has not been flown.

**Checked** by brute force: the match on 60,000 random tables of up to 5 by 6, sum and list; the
whole of `assign()` on 20,000 random scenes of up to 4 sockets and 5 agents, against every match
there is under the rules of `assign.h`, with keep price, pins, corridors, shut seats, traits, pair
costs, locked agents and missing owners, reasons included; least causes on every infeasible one of
40,000 tables, that they are closed, one agent short, and that no part of them is.

**Time**, one thread of a machine others were using: at 256 by 256 the match takes 0.05 to 10.5 ms
on eleven tables, ordinary and adversarial, the canonical form included; all of `assign()` 18 to 23
ms, most of it the 65,536 estimates.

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
body at rest in the owner's frame. Release A's claim for all other pairs is untouched: **no
commitment and no entry puts a bystander in conflict.** Two pairs are left out, and nothing is
claimed for them: an agent in a corridor and one locked at the same owner, and a bystander at an
owner in which the host locks an agent that had not been let in.

**Argument.** The certificate of section 4.3 covers the owner for the whole path. For the others the
path is an ordinary contingency, checked by I like any other; `keep`, the remainder of last tick's
plan, is always a candidate, so the induction of release A goes through. An agent enters only with a
tier 0 plan. The owner grows only on a tick on which every bystander's remaining plan already keeps
clear of the larger sphere (`ask_for_room`), so that plan is still a candidate afterwards. A body
that appears by being let go has a certified way out that is clear of everybody's plan and of the
others let go with it; that holds for one tick, and the grant for one snapshot.

**Assumptions**, besides those of release A:

1. The owner's motion departs from constant velocity and constant angular velocity by at most
   `motion_uncertainty` (0.05 m/s²) at the agent's distance, for as long as the way out takes (up to
   4.1 s). |w| and |r| have no other limit than that the entry test passed.
2. The pilot flies the order to within `pilot_uncertainty` · 1.7 = 0.034 m/s² of acceleration and
   keeps turning at the ordered rate after orders stop; its attitude error does not grow. It
   answers no later than `Ability::response_time`. Against the owner a second path is certified for
   that; against everybody else every new plan of a pair in which one has a dock keeps `late_by()`
   more: response_time · |a₀ t − (v(t) − v(0))| at its largest, and what lost ticks leave open
   (`Retreat::astray`), for each of the two. `keep` is asked for the required gap, so that what was
   certified may be used up. Pairs without a dock are asked for what release A asks.
3. `max_acceleration`, axis limits and authority are truthful in every direction. Nothing is asked of
   `max_braking` but that it holds against the motion.
4. The host's promise about the hull (section 2), and sockets that say where they are.
5. The way in and out is planned only through the funnel. Another body that starts to turn towards
   the corridor after entry, or stops in the way out, is **not** covered: checks F and N see it, and
   the agent takes the way that keeps clear of it (section 4.2). If orders then stop as well, it
   flies out into that body: nobody without orders can avoid one. With a body made to cross at 1 to
   6 m/s and the orders cut at every second tick 9,429 of 101,001 cuts came too near to it, as many
   as before (9,650).
6. The agent entered with this library's order. One unlocked without `ReadyToRelease` has a way out
   from the owner, but nobody has checked it against others.

**Not claimed**: hull clearance as such; liveness; a bound on the time to dock; anything when the
owner manoeuvres harder than declared (the agent leaves, `OwnerManoeuvring`, on the certificate it
had).

**Evidence of the prototype (P).** Orders were cut at every tick of the approach: 14,944 cut-offs in
18 cases with spheres and the cassette, w from 0 to 0.24 rad/s about three axes, with a steady push,
latency, and response times of 0.3 and 0.45 s: 0 left the funnel, 0 hull contacts (43,944 of the
state before gave 0 as well). The check can fail: with a push eight times the declared one 9 of
2,052 left it, at sixteen times 332 did and 16 hulls touched (before). In the 660 random flights 0
steps were outside the regions of section 3 and 0 hulls touched; the least distance between two
spheres was 1.62 m. **Four flights had conflict ticks, 33 in all**, every one with sensor noise
(risk 1); none came from a commitment or an entry. That is evidence for the construction, not for
the code.

**Evidence of the code (C).** B01 with orders cut at each of the 385 ticks from entry to latch: 0
broke a rule, the least room in the funnel 0.050 m of the 0.10 m it is wide at the socket, 0.143 m
between the hulls, at most 1.85 s until outside S. In all scenes of section 12 and 1,200 random
flights 0 steps were outside the funnel of a drone in its corridor and 0 hulls touched. Conflicts
are in section 15.

---

## 10. Fields, validation, memory and cost

| Struct | New | Validated |
|---|---|---|
| `Snapshot` | `sockets` | ids unique; owner_kind Contact, axis unit to 1e-6, slope in [0, 1], funnel_radius in (0, 1] m, capture.position in (0, funnel_radius], capture.angle in (0, 0.1] rad, the other tolerances > 0, else `SocketOutOfRange` |
| `Agent` | `docking` | command is an enumerator; two locked in one socket: `SocketLockedTwice` |
| `Ability` | `turn_rate`, `turn_acceleration` | ≥ 0. 0 means "not to be turned": `CannotDock` |
| `Contact` | `acceleration`, `angular_acceleration` | finite, bounded |
| `Guidance` | `angular_velocity`, `socket`, `position`, `coast_acceleration`, `retreat_acceleration`, `retreat_time` | |
| `Memory` | `dock_count`, `docks`; version 7, and 8 with `cleared`, `turn_tick`, `turn_best`; 9 with `room_owner`, `room_turns`, `room_offset` per agent | count ≤ max_agents |
| `Config` | `docking` | ranges in `settings.h`. None depends on dt: a host that never docks cannot be refused for them |
| `Limits` | `sockets`, `docking` | 0 without release B |
| `AgentDebug` | shoe against socket, retreat | |
| `GroupReport` | `unmatched` is used, `required_missing` | |

**When a group is ready.** `arrived` counts guided members within the `ArrivalPolicy`, those with a
socket only at `ReadyToLatch`, and members that are locked, unless their command is `Withdraw`.
`required_missing` counts, at the owners a member is committed to or locked in, the required sockets
in which nobody is locked and for which nobody is `ReadyToLatch`; whose member that would be does
not matter. `ready` is true if all guided and locked members have arrived, there is at least one,
and `unmatched` and `required_missing` are 0. So with seat 3 of B02 shut the group is not ready
however well the other three sit (scene 9, and B02).

New `Reason`, `Phase` and `Problem` values are at the end of their enums: no number of release A
changed. Not problems but reasons: socket not in the snapshot, owner missing, socket taken, two
agents committed to one socket (the second waits), staging too close, an axis that leads into the
owner.

**Determinism.** Same rules as release A: + − × ÷ and sqrt only, `turned()` by a series, order of
input irrelevant (sockets by ascending id, docks by ascending agent id), nothing accumulated but the
bias. `rebase()` moves the owner's remembered position and velocity.

**Hashes.** `hash(orders)` includes the new fields only for orders that have an orientation or the
kind `Approach`, so all order hashes of release A are what they were. State hashes changed with
memory_version 7 and again with 8 and 9; with the new fields left out and the version number put
back, the 35 pinned ones are the old ones.

**Sizes.** `Guidance` 488 bytes (was 376), `DockMemory` 432, `Memory` 384,056 (was 261,168).
Workspace + 128 per socket + 1,024 per docking agent; for a host without sockets unchanged. The four
seats of B02 with six candidates need 6.7 kB more.

**Cost.** Without sockets: a few comparisons per agent in validation and an empty branch per phase.
Measured with everything in place **(C)** against `048d297`, the last commit of release A alone:
12 alternating runs of `flightweave_benchmark` pinned to one core, nothing else running, GCC, each
tick at its fastest, mean over the ticks of a flight:

| Flight | `048d297` | Now | |
|---|---|---|---|
| sparse, 30 agents | 0.1308 ms | 0.1312 ms | +0.3 % |
| crowded, 30 | 0.3136 ms | 0.3139 ms | +0.1 % |
| sparse, 84 | 0.6285 ms | 0.6197 ms | −1.4 % |
| crowded, 84 | 1.3339 ms | 1.3321 ms | −0.1 % |

After the repairs of 31 December 2026, measured in the same way against commit 5cb7dea, 12 flights of
each in turn: −0.3 % and +0.2 % with 30 agents (sparse, crowded), +0.2 % and +0.2 % with 84. The same
program against itself gave up to 0.6 %. With sockets a step got dearer: B02 38.8 µs on average for
35.3 (+10 %), 40 flights of the wide crowd 31.1 µs for 29.7 (+5 %).

After the review of the repaired code, 30 flights of each in turn against commit 63e90c6: the median
of the pairs is +0.04 % and −0.12 % with 30 agents (sparse, crowded), +0.51 % and −0.07 % with 84, and half
of the pairs lie within 1.5 % of nothing; 0.16 % more instructions (sparse, 84). With sockets a
step of B02 takes 39.6 µs for 38.9 (+2 %), and one of the wide crowd 37.9 for 31.2 (+21 %): whoever
is in a corridor with a body about that nobody guides now looks at more ways out.

With sockets **(C)**, median of whole `step()` calls, fastest of 5 flights: B01 11.5 µs with the
drone in the corridor and 3.3 µs outside; B02 21 µs with nobody in a corridor and 55 µs with three; four
drones in four corridors 109 µs. The slowest ticks took 0.14 ms in B01 and 0.6 ms in B02.
**(C)**, module by module, one core, nothing else running, GCC: checking one given way out 3.1 µs in the
median (at most 14), finding one 17 µs (59), and one whole decision in a corridor 11 µs (99 % under
37, most 0.17 ms), over 135,000 ticks of random flights.

---

## 11. Parameters

`Config::docking`, defaults in `settings.h`:

| Field | Default | What it trades |
|---|---|---|
| `staging_gap` | 4.0 m | less is quicker, but below 3.42 m (B01) a Hold does not come to rest |
| `waiting_distance` | 4.0 m | room beyond the end of the farthest retreat of that owner |
| `entry_position`, `entry_speed` | 0.25 m, 0.10 m/s | |
| `entry_angle`, `entry_rate` | 1°, 1°/s | the hull promise allows twice capture.angle at 1 m |
| `approach_brake_fraction` | 0.35 | of the planning acceleration; the rest is for disturbances |
| `position_gain`, `speed_gain` | 1 /s, 2 /s | damping 0.71 |
| `pilot_uncertainty` | 0.02 | of the contingency brake |
| `withdraw_speed` | 1.0 m/s | an unhurried way out |
| `latch_time` | 10 s | how far ahead the corridor must be free |
| `turn_time` | 20 s | without progress, before the next one may try; and before one in the corridor backs out |
| `turn_share` | 0.8 | of turn_rate that following the owner may use |
| `station_share` | 0.7 | of acceleration and speed cap that staying at the staging point may use |
| `release_margin` | 1.0 m | more than the required gap, before `ReadyToRelease` |

`Socket`: funnel 0.10 m + 0.25 per m, approach_speed 0.5 m/s, motion_uncertainty 0.05 m/s², capture
0.05 m, 0.05 m/s, 1°, 0.5°/s, 0.5 s. The way out is certified with the shoe swung by capture.angle,
so capture.angle · |c| has to stay well below capture.position: 0.03 rad with a shoe 4 m from the
origin and 0.10 m let nobody in, `NoWayOut` **(P)**. A precession counts as uncertainty: 0.0032
rad/s² at 19.5 m is 0.062 m/s², more than the default. `MatchPolicy`: keep_price 5 s, empty_price
600 s, cruise_speed 4 m/s.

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
6. speed and acceleration limits, and continuity, as in A01. More than `max_acceleration`, up to
   `max_braking`, only against the motion, and within the box of the body axes. With a thrust lag
   only the size is judged.
7. a latched body goes to the seat of the socket it is latched in and stays there: caught within
   3 m of it, drawn in by at least 0.02 m/s and 0.015 rad/s, and from then on within 1 mm and
   1 mrad of it, with its velocity and turn rate to 1 mm/s and 1 mrad/s.

It must be shown to fail: a trajectory moved 0.2 m sideways, one turned by 3° at contact, one that
closes at 1 m/s, two in one corridor, a latched body in the wrong place, in the seat of another
socket, or drifting off by 0.3 mm/s, a brake used to set out with. `tests/test_docking_check.cpp`
plants these and more.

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

**Then JetSelect**: B01, B02 with all its drones, one cassette seat, and dockings with nozzles that
are stronger one way than another, with rigid bodies through `examples/jetselect`, same checker, same
limits.

**Scenes that break weak designs**, each a test: w = 0.2 and 0.24; w = 0.3 (must refuse outside,
`SpinTooFast`); cassette about x at 0.13 (slow) and 0.15 (refuse); start on the far side,
(−80,30,20); four neighbours, own corridors and one shared; a vessel of 4 m sweeping the corridor at
entry and at contact; cancel at 10 cm, at 1 m, at the staging point; socket closed at contact and
reopened; socket gone at contact; owner gone at contact; lock while not ready; unlock without
asking; undock with two waiting; owner accelerating 0.05, 0.1 declared, 0.2 undeclared; latency 0 to
4 ticks; permuted input; `rebase()` in the corridor; save and restore in the corridor; regrouping in
the corridor; a seed-driven crowd (1 to 2 vessels, 1 to 8 drones, 200 flights).

**The scenes of the second review.** Each is a test the implementers must fly, with the checker on.
In all of them: 0 conflict ticks (but 3c and 3d, section 4.2), 0 steps outside the allowed regions,
0 hull contacts. The prototype's column **(P)** is there to compare with. The scenes are in
`host/src/docking_scenes.cpp`, flown by `tests/test_docking_flight.cpp`.

| # | Scene | Must | Prototype | The code **(C)** |
|---|---|---|---|---|
| 1a | Two locked in seats 7 m apart, one corridor, both `Withdraw` on one tick; w = 0, 0.1. Let go whoever is granted | never two granted on one tick; the second once the first has left the corridor and is clear | 16.6 s, 17.85 s | 31.9 s, 28.75 s: the second waits until the first is on its way, 23 m clear |
| 1b | The same 10 m apart; the crew of four at the cassette, own corridors and one shared; latency 0 to 2; w to 0.2 | own corridors: together, gap ≥ 1.5 m planned; shared: one by one | first tick, 2.72 m; about 12 s apart | first tick, 3.40 m; 12 s apart, at w = 0.2 one of the gaps 21 s |
| 1c | A grant is not used; it is used one tick late; one of several granted stays locked | it is asked afresh every tick; who is let go stays certified | not flown | the same grants are asked afresh, 0 conflicts |
| 2a | 10 m sphere, two sockets, one corridor; agent 1 has 0.5 m/s², w = 0.2 and 0.18 | agent 1 `SpinTooFast` without ever having the turn; agent 2 enters | 30.1 s, 26.1 s | 30.0 s, 26.05 s |
| 2b | The same at w = 0.1 | agent 1 gets a turn and loses it; agent 2 enters | agent 1 `NoWayOut` (2 mm short); 57.1 s | agent 1 is not let in; 19.45 s |
| 2c | An agent pushed on and off its station for longer than turn_time while another waits | the turn ends turn_time after the last progress | pushed 10 times from 11.5 s on; 2 enters at 42.4 s | 2 enters at 42.35 s |
| 3a | 15 m sphere, X on the rim taken, Y deep at (0, 0, −5.65) with axis −z, a waiter for X that comes from below | the one for Y gets ready | 90.7 s, waiter at 53.8 m | 90.35 s, waiter at 53.8 m |
| 3b | An agent inside that comes no nearer for turn_time: approach speed 0.2 m/s and a body that stops 30 m out | `Stalled`, backs out, the next one gets the turn | from 68.0 s; 2 enters at 84.5 s | out at 74.0 s; 2 enters at 85.3 s |
| 3c | A body of 1 m that appears after entry, crosses at 1.5 m/s and stops 19, 21, 22, 24, 27, 30 m out on the axis; approach speed 0.1 and 0.5 m/s | never nearer than 1 m to it; at 0.5 m/s it goes in and gets ready, at 0.1 m/s it gives the corridor up | ready at 37 to 38 s; 2 enters at 24.4 s | at 19 m it backs out instead and 2 is ready at 64.95 s, which will do as well (section 15). At 21, 22, 24, 27 and 30 m ready at 37 to 38 s; at 0.1 m/s as asked |
| 3d | The same at 24 m, with `Withdraw` when it is in front of the socket; then the body goes away | stays in the corridor; leaves when the way is free | the same | the same, out at 98.1 s |
| 4a | An escort on a slot at 14.8, 16, 18 and 24 m; at 20 s a drone 100 m away is committed | no jump at the commitment; the escort is led out, `MakingRoom`; docked | escort to 21.5 m | to 21.5 m; ready at 56.75 s |
| 4b | An agent without a goal at 16 m that stays; then leaves at 90 s | `OwnerCrowded` naming it, no entry; entry after it has left | enters at 115.3 s | enters at 92.95 s |
| 4c | Three passers-by at 15 to 16 m during entry | 0 conflicts for them too | 0 | 0 |
| 5 | Axis turned round, w = 0, 0.02, 0.1 | `AxisInward`; never nearer than S; the tick is not rejected | 52.9 m | 52.9 m |
| 6 | `assign()`: committed to a shut required seat, optional open one 13 s nearer; then a required open one that only this agent can fill | stays; then moves | table only | as asked (`test_assign.cpp`) |
| 7 | `assign()`: pinned against in the corridor, in the corridor against locked, two in one corridor, two pinned, one `Leaving` with `Approach` | one seat one agent; the loser has its reason and may get another seat | not run | as asked (`test_assign.cpp`) |
| 8a | An agent loses guidance in the corridor and drifts out | the next one enters once it is outside S | 40.9 s | 52.75 s |
| 8b | The same, and it stays inside S; then the host locks it or tows it out | the corridor stays taken and it is named; then it is free | first part; never enters | named; enters after it is latched or towed |
| 9 | B02 with seat 3 shut; then a member unmatched on its slot; then all locked | `ready` false, `required_missing` 1; false; true | not flown | as asked |
| 10 | A second agent, of 3.3 and of 6 m, is committed to the socket while the first is at 0.5 and 0.3 m; w = 0.1, 0.2, 0.23 | S and the staging point of the first do not move by a bit | 0 conflicts | 0 conflicts |
| 11 | Random spins to 0.24 rad/s at B01 and the cassette: compare `entry_test` with a scan every 0.01 m | what is let in and has a gap in between flies by a slower candidate | cassette 0.135 in, 0.14 refused | as asked |
| 12 | Socket position alternating by 1e-15 m; q and −q alternating; a move just below and just above the tolerance | no turning back, except above | 31.75 s | as asked; moved by twice the tolerance it backs out and comes again |
| 13 | capture.angle 0.11, capture.position above the funnel, funnel_radius 1.1 | `SocketOutOfRange` (in `test_docking_surface.cpp` already) | | as asked |
| 14 | The order of every candidate, `brake` and `keep` too, through `reference()` | equals the certified path, second for second | not run as a test | as asked (`test_approach.cpp`) |
| 15 | response_time 0.1 to 0.45 s with a pilot that begins the retreat that much later, cut-offs at every tick; 0.5 s | 0 leave the funnel; `NoWayOut` | the same | 0 of 301 for each; `NoWayOut` |
| 16 | Two seats 7 m apart, one locked, one coming in | docks; the checker's hulls do not touch | w = 0, 0.05, 0.1: ready at 48 s, spheres 0.40 m, hulls 3.20 m | ready at 48 s, hulls 0.15 m from the owner |
| 17 | Latency 0 to 4; 1, 2 and 3 orders lost now and then in the corridor; w = 0.05, 0.2 | never outside the funnel. With one lost it docks | **not reached** at w = 0.2 with latency 2 and 4, where one lost order in seven is enough to keep it out; with 3 lost it never docks and leaves each time. Safe in all of them | with one in eight lost it docks at every latency; with two or three in a row never. Never outside the funnel |

Three more that the prototype showed to be hard: an agent parked 15 to 16 m from the centre of the
10 m sphere that is then committed (ready after 140 s, from 17 m on after 58 s: risk 10); a crowd at
a quickly turning owner; push and noise together.

**The trials.** The scenes above missed the four faults of section 15: every drone in them brakes as
it accelerates, hardly any has an escort beside its owner, none is called back in front of a body
that passes. `host/src/docking_trials.cpp` has families of flights for that, with what each must
show beside it, flown by `tests/test_docking_trials.cpp`. The demands come from the brief and from
sections 2 and 4, not from what the code does. The last column is the code before the repair (commit
5cb7dea).

| Family | Flights | Must | Before the repair |
|---|---|---|---|
| Unequal engines | ball and cassette, three spins each; 0.6, 1 and 2 m/s², brake 1 to 6 times that; six boxes of body axes with one weak side | orders cut at every tick: nobody leaves the funnel. Ready wherever a drone with the lesser of the two in every direction gets ready | ratio 3 and more: up to 482 of 642 cut-offs leave the funnel. The boxes: none |
| Thrust lag | 0 to 0.3 s, declared, latency 0, 1, 3, cut at every tick; the same with another drone that flies past, 600 flights; seeds 6601 and 13167 of the crowd | ready in 120 s, no conflict, 1 m | alone: as asked. Past another one: 0.85 m to the vessel after a call back. The seeds: 0.53 and 0.39 m between two drones |
| A body crosses | 19 to 26 m out, 1 to 6 m/s, straight and slanting, 16 to 36 s after the start; left alone, called back 2 to 5 s before, called back and sent again | never nearer than 1 m; then ready, or outside | 47 of 2,268 flights nearer than 1 m, down to −1.47 m; two of them touch the hull |
| Escorts | slots at 14.8 to 22 m, 0 to 150° from the axis, w = 0 to 0.1; one to four, 0.5 to 2 m/s² | the drone is ready within 240 s | not in 140 of 296 |
| Bystanders | an agent without a goal at 15 to 32 m, sent away after 120 s | ready, or told who is in the way; ready once it is gone | as asked |
| Crews | four told to withdraw past an agent without a goal | all out; who waits is told why and by whom; no conflict | all out; nobody is told anything; 83 conflict ticks in 3 flights of each kind |
| The wide crowd | one or two vessels, balls and boxes, one to six drones of unequal strength; escorts, bystanders, passers-by, crossing bodies; noise, push, lag, latency, lost orders; call-backs, changes of socket, undockings | no rule broken; whoever can dock docks | see below |

`flightweave_school --crowd-docking <first seed> <count>` flies the wide crowd: a line for every bad
flight, a summary, exit code 1 if a rule was broken. The suite flies seeds 0 to 99 and 24 that
went badly once, and four with pilots that give half of the declared thrust. Conflicts are counted and not judged there: with noise they are risk 1.

Seeds 0 to 2999 before the repair: 7,179 dockings, half of them within 46 to 48 s of the last order
to dock, 95 % within 154 to 168 s. A rule was broken in 33 flights, there were conflict ticks in 284,
15,414 in all, and in 454 flights 696 drones never got in; `OwnerCrowded` is the reason they were
given most often. In most of the 33 a drone that is called back, or sent to another socket, just
outside the full gap dips into it before it turns, to 0.83 m at the least (risk 1). The checker
reports the drone that got another socket (seeds 886 and 2702) as metres outside the funnel of the
new one. The bad ones:

| Seeds | What | Nearest |
|---|---|---|
| 235, 979, 2337, 2652 | a drone in the corridor and one that flies past or steps aside. **Only 235 has a thrust lag** | 0.64, 0.22, −0.51, 0.01 m |
| 532, 1509 | a body crosses the corridor, and nobody is called back at that moment; the drone reports the conflict | 0.38, −3.20 m; in 1509 the body goes through the hull |

After the last repair 5,000 seeds that nobody had looked at were flown, and as many of the crowd of
section 12. The numbers beside those of the code before are in
[limitations.md](limitations.md#docking), with the flights that still break a rule.

---

## 13. Modules and integration

Internal headers have the contract of every function. **One owner per file**; five work packages
that touch no file of another:

| Package | Files | Does | Needs |
|---|---|---|---|
| 1 geometry | `core/src/socket.cpp`, `retreat.cpp`; `tests/test_socket.cpp`, `test_retreat.cpp` | where shoe and seat are; the certified way out | `path.h`, `turned()` |
| 2 approach | `core/src/approach.cpp`, `dodge.cpp`; `tests/test_approach.cpp`, `test_docking_swept.cpp` | one agent in a corridor: law, entry, choice, order; where to once it is out | 1; `select.h`, `path.h`, `planning_limits.h` |
| 3 dock and integration | `core/src/dock.cpp`, `room.cpp`, `step.cpp`, `orders.cpp`, `giveway.cpp`, `planning_limits.cpp`, `preferred.cpp`, `diagnostics.cpp`, `validate.cpp`; `tests/test_dock.cpp`, `test_docking_surface.cpp`, `test_docking_waiting.cpp` | life of a docking, turns, waiting; the calls in the pipeline | 1, 2 |
| 4 assign | `core/src/match.cpp`, `travel.cpp`, `roster.cpp`, `assign.cpp`; `tests/test_match.cpp`, `test_travel.cpp`, `test_assign.cpp` | the match | 1 (geometry only) |
| 5 host | `host/`: `pilot.*`, `simulator.*`, new `docking.*` (host side of the life cycle, scenes) and `docking_check.*`; `examples/jetselect/`; `tests/test_docking_flight.cpp`, `test_docking_check.cpp` | flies and judges | public headers only |

1, 4 and 5 can start at once, 2 with the headers of 1, 3 last. Public headers and `model.h` change
only by agreement of all.

**Edits to release A's files**, all in package 3, each without effect when `dock == npos`:

(All of this is done, as listed.)

- `step.cpp`: the calls listed at the head of `dock.h`. `AgentView::dock = npos` for all first. Skip
  every call when there are neither sockets nor docks in the previous Memory. After
  `dock_targets()`, a guided agent with a dock and no plan yet gets `rest_velocity` from its target.
  Remove nothing else. `ask_for_room()` after the last contingency and before the first decision;
  `grant_releases()` after the last order.
- `giveway.cpp`: an agent does not give way to the owner of its own docking. Where it has found
  nothing, or only an owner with sockets, `make_room()` is asked (`room.cpp`, package 3).
- `planning_limits.cpp`: in the two derating conditions an `Approach` plan is treated like a `Hold`:
  its achieved acceleration says nothing about authority.
- `preferred.cpp`, `cruise_for`: for an agent with a dock the leg is `leg + riding` in place of the
  larger of the two; else it trails a turning staging point for ever at a speed equal to the point's
  own.
- `orders.cpp`: `approach_order()` and `dock_order()` after the order is made, and
  `approach_schedule()` after `commit_plan()` of an `Approach` order.
- `diagnostics.cpp`: `GroupReport::unmatched`, `required_missing` and `ready` as in section 10; the
  debug fields.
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
| The spin limit was derived for one speed and does not hold at another | tested at entry, at stated depths, at the speed to be flown |
| Certificate of a nominal state; no `keep`; fixed curvature | realised state; `keep` is a candidate; bow from the actual path |
| "Any other body is covered by the check" | not a body that turns later: assumption 5 |
| Checker trusted the body origin | it judges the shoe, the tilt, the closing speed and the hull |
| Proxy grows when the lock is acknowledged | it grows when an agent is let in, and only when nobody is in the way (below, 4) |
| Crew undocking: no way to say so, and an agent left alone in a socket | `ReadyToRelease`; an agent in a funnel is taken as Inside whatever the command |
| Optional seats outranked any flying time | `empty_price` |
| Keep price per agent moved: a newcomer displaced a committed agent for nothing | per broken pair |
| An occupied seat cancelled the agent waiting for it | it may keep it |
| The right to a corridor granted long before entry | the turn is only a place in the queue; the corridor is taken at entry |
| Release without naming the socket | `docking.socket` stays set |
| `reference()` for both the shoe and the origin | the origin, always |

**The second review**, of the first version of this page and its headers. "Flown" is the prototype.

| # | Defect | Now | Flown |
|---|---|---|---|
| 1 | A crew was let go all at once, 0.40 m apart | granted one after the other; each way out counts for the next; a grant lapses with the snapshot | yes |
| 2 | One with the turn that never arrives held it for ever | the turn is counted from when it is given; `SpinTooFast` before the turn | yes |
| 3 | Who waits could stand where another socket's retreat ends | radius over every socket of the owner; `Stalled` in the corridor | yes |
| 4 | The owner grew at the commitment | grows when let in, when nobody is in the way; `MakingRoom`, `OwnerCrowded` | yes |
| 5 | An axis into the owner was flown | `AxisInward` | yes |
| 6 | A shut required seat lost its agent to an optional one | `shut_price` | table only |
| 7 | Two agents settled into one seat | per seat, in one stated order; `SeatLost` | tests of `assign()` |
| 8 | One without guidance held the corridor for ever | free once it is outside S and not coming back | yes |
| 9 | A group was ready with a required seat empty | `required_missing` | with the code |
| 10 | A second commitment moved S of the agent inside | only who is locked or let in counts | yes |
| 11 | "Every depth" was eight | 0.1 m and 0.5 m steps, and called that | yes |
| 12 | Socket pose compared bit for bit | tolerance, named fields | yes |
| 13 | capture.angle and the funnel unbounded | ranges in `validate.cpp` | tested |
| 14 | `brake` and `keep` not defined as orders | table at `approach_order` | as flown |
| 15 | Certified path not the one ordered | the order's own; the late one certified as a second | yes |
| 16 | Table claimed a check against docked neighbours | not checked, and said so | |
| 17 | Lost orders counted as zero acceleration | the stages of the last order | yes |

On 16: to check them as spheres is not honest work. Neighbours whose spheres overlap when docked are
allowed, so the check would have to be switched off exactly where it matters; and where they do not
overlap, the funnel already keeps the distance the host laid the sockets out with.

Found while settling these: with a blocked way out an agent flew out into what blocked it (section
4.2, scenes 3c and 3d). The review had not shown it.

Found while writing the interface: a rule `speed_gain · dt < 1` in `validate()` refused release A
hosts with a period of 0.5 s. The law limits the gain itself.

---

**The review of the built and repaired code**, by two sceptics with programs of their own (the second
review in [limitations.md](limitations.md#docking), which counts those of the code). All
flights on the reference host **(C)**; what is left is in [limitations.md](limitations.md#docking).

| # | Defect | Cause | Now |
|---|---|---|---|
| 1 | A drone in its corridor or its seat was run over by a body on a constant course, 3.3 m deep at worst, called back or not | every way out was judged by its brake at the end, so none looked better than staying | what the drone can do outside counts: `dodge.h`, section 4.2 |
| 2 | A member on the trailing side of a turning owner blocked an entry for ever, 79 of 3,549 | led out of the arc it flies, judged on the straight line it is predicted on | the line counts too, section 3 |
| 3 | A member near the axis blocked a release for ever, 6 of 1,737 and 13 of 7,008 | the room was that of another way out, with less margin than the grant asks for; a passing side that kept the member from moving | the same way and margin; no side |
| 4 | `assign()` asked every second sent a drone to and fro | the entry speed asked of one still on its way | asked at the gate only, section 8 |
| 5 | An undocked drone without a group drifted off at 1 m/s and more | only a rest velocity, and a hold keeps the speed its tolerance leaves | a place beside the owner, no hold |
| 6 | Whoever stood still in the corridor because of a bystander said `Valid`, for up to 20 s | nothing was set for it | `Waiting`, `OwnerCrowded` and who |
| 7 | An entry refused because of somebody who does not dock said `CorridorTaken` | one reason for every agent | `OwnerCrowded` |

Found while repairing 1, on new seeds each time: a body that comes slowly closes the way out long before
it is there; who asks every tick whether to leave goes to and fro; who is half way out must not need as
much as to set out; and the dodge outside must not stand in for the guided agents on the way (section 4.2).
What is left are flights in which every way is bad once it is out half way, 6 in 33,244.

**What building it changed.** Three rules, each because a scene failed without it:

| Rule before | What it did | Now |
|---|---|---|
| Whoever stands in a funnel nearer than S is taken into the corridor | S has the owner as large as this agent would make it. Between that and S for the owner as it is an ordinary agent may be, with a plan of its own; taken over by the corridor it was in conflict | nearer than S for the owner as it is |
| Out of the funnel ends the approach only nearer than S | after lost orders the law of the corridor brought a drone back round the owner from 27 m out | at any distance |
| The hold time runs from the first tick in the tolerances | with noise, ready was claimed when the truth had held for 0.467 s of 0.5 s | from the second; not with hold_time 0. Ready comes 0.05 s later. 3 of 1,000 noisy flights still do it |

---

## 15. Known risks

**A review of the finished code (30 December 2026) found four serious faults, repaired on the 31st:** the
certified way out counted on the brake of a drone in a direction in which it has only its
acceleration; a corridor and a drone in transit could lose the invariant; a drone called back backed
out into a crossing body; an escort near the owner blocked a docking for ever. What is left of them,
with numbers, is in [limitations.md](limitations.md#docking), and so are the flights of the wide crowd
that still break a rule. Where the figures below say less, that list is right.

**Two sceptics attacked the repaired code** on the same day and found more, repaired since then as far
as [limitations.md](limitations.md#docking) says: end of section 14.

**Known failure.** One flight of section 12 does not do what is asked of it. It is flown in the suite
with its demands unchanged (`known_crowd_conflict` in `tests/test_docking_flight.cpp`), and turns the
suite red if it fails in another way, or not any more. No rule of the checker is broken in it.

- **The crowd, seed 138 of 200: 6 ticks of `UnavoidableConflict`** (risk 1).

**Decided by the product owner on 31 December 2026.**

- *3c, a body stops 19 m out, approach speed 0.5 m/s.* The drone backs out while the way is clear,
  and the one waiting for the other socket goes in and is ready at 64.95 s; the first comes to 5.58 m of
  the body, with 27 ticks of `UnavoidableConflict`. The scene asked for the prototype's behaviour,
  to go on in, and was a known failure. Nearer than 20 m either will do now. With the body 21 to 30
  m out it goes on in and is ready, with 102 ticks of conflict, because the way out is blocked, and
  that is the truth.
- *Called back while a body comes by,* a drone may go on into its corridor and wait there until the
  body has passed. The checker had counted that as a fault.

**The trials of section 12 pass, all of them.** Against the code of commit 5cb7dea fifteen tests of
`tests/test_docking_trials.cpp` and one of the JetSelect example ("a drone that brakes harder than it
accelerates") failed, because of the four faults.

1. **Conflicts under noise. Not solved.** Two certified ways out that must stay 1.50 m apart are
   measured as 1.40 to 1.50 m when noise, a push or thrust lag moved a drone some millimetres to
   centimetres off its path; sometimes release A's derating of a drone that lags then shortens its
   brake. Same as release A. **(C)** in 1,200 flights of the crowd 8 had such ticks, 454 in all
   (before the repairs of 31 December 2026 11 and 211; over 13,000 other flights 100 and 3,547,
   before 129 and 4,333; since drones set free stay beside the owner 18 of 3,000 new flights, 11 when
   they do not);
   with exact pilots, without noise, push and lag, none of the same 1,200. Seed 790, which is
   not one of them, shows the dip of a drone called back: just outside the clearance, it dips to
   0.93 m of the vessel before it turns, in its funnel and on its certified way out.
   No library can turn it on the spot. **The product owner decided on 31 December 2026 that this is
   allowed:** a drone called back while it is coming in, just outside the clearance of its owner,
   keeps the right to its corridor until it is out. The checker holds it to that: it may come no nearer
   than half a second at its closing speed and the brake after that take it, never faster than the
   approach speed, and funnel, tilt, hulls and the one-in-a-corridor rule hold as for everybody. One that goes on in
   is still caught (`tests/test_docking_check.cpp`). Later on the same day it was
   allowed to wait in its corridor while a body comes by (above). No other rule is relaxed. The
   library states
   a tighter bound beside `Socket::approach_speed`; it was kept in all 36 such flights of 14,200,
   0.157 of 0.169 m at the most. 7 of the 2,814 drones in these 1,200 flights were not
   latched at the end.
2. **Release at high spin.** With w = 0.2 and two waiting the first version had 5 conflict ticks
   after the release. None since the grants are checked against each other and the waiters stand
   further out, in the few cases flown. `release_margin` is a choice, not a proof.
3. **A long way round.** With slow turning (0.05 rad/s) and the socket on the far side a drone can
   chase the staging point for a minute. It arrives.
4. **The forecast is no proof** (assumption 5), and the time it looks ahead is a guess about the
   host's latch.
5. **The hull promise** is the host's and nobody checks it in flight. B01 touches at 2.96° of tilt,
   at 1.93° if the shoe is 5 cm too deep, at 0.89° if 10 cm **(E)**. A host with a tighter hull sets
   a smaller capture.angle.
6. **Compound owners** count as one sphere while in use. Long vessels lose the space beside them.
7. **Uncertainty is quadratic in time.** A socket deep inside a large keep-out needs a long way out:
   at 4.05 s 0.05 m/s² is 0.41 m of funnel, with the pilot's share 0.69 m. Twice the declared
   uncertainty made 3.6 % leave the funnel, four times 27 % **(E)**.
8. **Memory is 47 % larger** (384,056 bytes for 261,168) for every host, docking or not. Accepted: capacity is a compile-time
   choice.
9. **Many required seats, few agents**: the cause shown is one of several.
10. **An agent beside the owner may take long.** Release A stalls an agent that is within the
    comfort distance of a sphere and whose goal is round the corner: from 16 m to a point at 23 m on
    the other side it does not arrive with release A alone **(P)**. A docking gets out of it only by
    stepping back to a waiting place: ready after 140 s instead of 58 s, in the code as well **(C)**. It was 62 s before, because
    the owner grew over the agent and pushed it out. The same thing keeps an agent circling a
    turning owner now and then (2 of 1,527). A larger `staging_gap` (5, 6 m) did not help.
11. **A slow pilot against others.** Allowed for in pairs with a dock (section 9, assumption 2);
    elsewhere the tracking tolerance (0.25 m) has to cover the difference, as in release A. The
    allowance is for new plans. Near a crossing body it left 7 of 4,129 flights nearer than 1 m,
    0.55 m at the least: the drone left while the forecast was clear, and its late thrust was not.
12. **An escort beside an owner in use** is kept off its slot for as long as anybody is docked where
    the larger sphere reaches it, and for as long as somebody goes in or out where its slot is in
    the way. **Who has no goal is never moved.** In 2,000 random flights with bystanders, 28 of
    4,670 drones were not latched after 1,500 s (before: 404): 18 `NoWayOut`, as many as in the same
    flights without bystanders; 9 with somebody without a goal in their way, whom they name; and one
    that backs out again and again, because its way out from near the seat ends too near to such an
    agent, 59 m from the vessel. That one names nobody. In one flight (81 ticks) a drone that has to
    back out of the corridor of a turning vessel meets one that stands there without a goal: least
    gap 1.19 m, as before. With noise, push, thrust lag, crossing bodies and call backs together,
    3,000 flights: 189 of 6,994 drones not latched (before: 579), 180 flights with conflicts
    (before: 440). The checker's gap was broken in 6 of them (before: 6). Four are the same flights
    as before; the two others are drones called back in front of a crossing body **(C)**.
13. **Lost orders.** With three lost in a row, again and again, nobody docks: each time the pilot
    has begun to leave. With one lost in seven, latency 2 or 4 and w = 0.2 it does not dock either.
    Safe, and without end if the losses are. **(C)**, ticks lost at random, 120 s: of those let in
    98 % arrive with none lost, 94 % with 15 %, 19 % with 25 %, 1 % with 40 %, none with 55 %.
14. **Shut in.** An agent whose way out is not clear stays in the corridor, and holds it, for as long
    as the body is there. The host sees `UnavoidableConflict` and who it is.
15. **Refused without need (C).** 13 of 2,291 drones were refused for ever, `NoWayOut`, at sockets
    turning fast. In every one of those looked at a denser search found a certified plan, with 1 to 8 cm to
    spare: `plan_retreat` tries five directions in one plane. A wider search is written and flown
    (3 of 2,291 left, the cassette served up to 0.16 rad/s), but it lets the cassette about x in at
    0.15 rad/s, which section 12 demands to be refused, and a step in which it searches takes up to
    three times as long. It is not in the code; the product owner decides. Not all refusals are
    needless: weak drones that were let in without a way out are refused now (with varied abilities
    33 of 2,291 not latched, before 20, and no conflict tick, before 339).

**Choices that belong to the product owner**, with the default taken: the funnel and tolerances
(B01's); 0.5 m/s approach speed; turn rate 0.3 rad/s and 0.5 rad/s² for the drone; latch_time 10 s
and turn_time 20 s; station_share 0.7; keep_price 5 s and empty_price 600 s; a pinned pair beats
eligibility; a lock is accepted when not ready; an occupied seat makes a required set infeasible.

---

## 16. What stays open for release C

Nothing here stands in the way of C02. Two payloads are two owners with sockets of their own. The
host-issued single-occupancy approach is `Socket::corridor` shared across owners, or the command
itself. A payload that is flown as one jetselect ship is an owner that accelerates: below
`motion_uncertainty` its crew may still dock and undock, above it they wait. Owners that are agents
(`Entity::Agent` in `Socket::owner_kind`) are reserved and refused.
