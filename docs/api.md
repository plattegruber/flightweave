# API

A tour of the public headers in [core/include/flightweave/](../core/include/flightweave). The
headers document every field; this page says how the parts fit and what you have to do. Include
`flightweave/flightweave.h` for all of it. Everything is in namespace `flightweave`.

Read [limitations.md](limitations.md) alongside. For the algorithm behind the orders see
[design.md](design.md).

## One call per tick

```cpp
Result step(const Snapshot& world, const Config& config,
            const Memory& previous, Memory& next,
            Workspace& scratch, std::span<Guidance> output);
```

| Argument | What it is | Who keeps it |
|---|---|---|
| `world` | Every agent, group and contact of the region, sampled at one instant | You build it each tick. The library keeps no pointer into it |
| `config` | Solver policy: clearances, margins, timers. May change between ticks | You |
| `previous` | The `Memory` the last committed step produced, or `Memory{}` | You |
| `next` | Receives the new `Memory`. Must not be the same object as `previous` | You |
| `scratch` | A `Workspace` bound to a block of bytes you reserved once | You |
| `output` | At least one `Guidance` slot per agent in the snapshot | You |

The function is pure. It keeps no state outside `next` and `scratch`, allocates nothing, throws
nothing and reads no clock. Separate worlds may step on separate threads, each with its own
`next`, `scratch` and `output`.

[examples/01_minimal.cpp](../examples/01_minimal.cpp) is a complete host in about 100 lines.

## Conventions

- **Units:** SI, doubles. Metres, seconds, metres per second, radians.
- **Frame:** one non-rotating reference frame for the whole snapshot. It may translate with the
  fleet. Nothing refers to a world axis: there is no up.
- **Rotations:** unit quaternions in the order w, x, y, z; Hamilton, active, right-handed; body
  axes to reference axes. Angular velocities are in reference axes. This is jetselect's
  convention.
- **Positions and velocities** are of the body origin. `Agent::control_point` (body axes) is the
  point that is guided to a slot.
- **Ids** are 64-bit and yours to choose. Agents, groups and contacts each have their own id
  space. `no_id` (all bits set) means "none" and is never valid as an entity's own id.
- **Array order never matters.** Results depend on ids only, and every tie is broken by id.
- **Every number must be finite**, including those of parts that are switched off, except the
  three fields documented to accept infinity (`Waypoint::corridor_radius`, `Waypoint::speed_cap`,
  `Style::cruise_speed`). No magnitude may exceed 1e12.

## Inputs

All in `snapshot.h`.

| Type | Holds | Notes |
|---|---|---|
| `Clock` | `tick`, `dt`, `seed`, `frame_revision`, `snapshot_age` | `dt` and `seed` must stay the same for the life of a `Memory`. Ticks must increase and may skip |
| `Agent` | id, group, `FlightState`, pose, `Proxy`, control point, `Ability`, spacing, priority, a slot or a destination, `Feedback` | One entry per drone, of every group |
| `Group` | id, `GroupMode`, `Frame`, route, standoff, `Style`, `ArrivalPolicy`, revision | Where a set of agents is going and how it should look on the way |
| `Contact` | id, `ContactKind`, pose, `Proxy`, margin, age, uncertainty | Anything that is not an agent. Never assumed to yield |
| `ProxySphere`, `Waypoint` | Shared arrays that proxies and groups index into | |

**Agent.** An agent with a group flies to its slot in that group's frame. An agent without a
group flies to `destination` if it has one. With neither it keeps its motion, is still protected,
and reports `Reason::NoGoal`. `FlightState` says whether the library may steer it:

| `FlightState` | Order | How others treat it |
|---|---|---|
| `Active` | Yes | A cooperating agent |
| `Uncontrolled` | `OrderKind::None` | Traffic at constant velocity that never yields |
| `Excluded` | `OrderKind::None` | Not there at all. Its owner's `Contact` proxy must cover it |

**Ability** is the motion envelope the library plans inside: `max_speed`, `max_acceleration`,
`max_braking`, optional per-axis limits in body axes, `response_time`, `command_latency` and
`authority` (0 to 1, scales the three limits; 0 means control is lost for now). It needs nothing
from jetselect. Every limit must be attainable for real. The library plans inside fractions of
them (`Config::safety`): 95 % of the speed, 90 % of the acceleration, 85 % of the braking for
contingencies and 60 % of that for arrivals, by default.

**Feedback** is optional and is how execution reaches planning: the pilot's status, the
acceleration it achieved over the last period, and its stopping distance if it has one. See
[Execution feedback](#execution-feedback).

**Group.** `mode` is `School` (slots are berths that matter at the end), `Formation` (every member
tracks its slot all the time) or `Escort` (a loose shell of radius `standoff` round the frame
origin). `Frame` is where the group is going: a track you give (position, velocity, acceleration,
orientation, angular velocity, age), or the body of an agent or contact in the snapshot
(`anchor_kind`, `anchor`). The frame's velocity is also the group's **rest velocity**: "stopped"
means at that velocity, never at zero in the reference frame, so an escort that brakes stays with
its leader. Bump `revision` when the group gets a new destination or leader; a target that merely
moves needs no bump.

**Contact.** `Obstacle` is a body whose motion is certain: it keeps its velocity exactly, is
checked without a time limit, and is routed around when it stands still relative to a group.
`Traffic` is a mover that is not yours: a constant-velocity assumption whose keep-out radius grows
with prediction time by `velocity_uncertainty * t` and `acceleration_bound * t² / 2`. Agents take
the whole responsibility for staying clear of any contact.

**Proxy.** A bounding `radius`, always required. Optionally a range of `ProxySphere`s fixed to
the body; they are used only when the bounding spheres alone do not show clearance. Every sphere
must lie inside the bounding radius. A body reported as spinning is checked as its bounding sphere.

**Membership** is whatever the snapshot says. There is no join or leave call: change
`Agent::group`, and the difference from the previous tick is reported as an `Event`. Agents may
appear and disappear between ticks.

## Outputs

| Output | Where | What |
|---|---|---|
| `Result` | Returned | Committed or rejected, why, counts by status, what capacity would have sufficed |
| `Guidance` | `output[0, result.guidance_count)` | One order per agent in the snapshot, in ascending id, including agents that get `OrderKind::None` |
| `GroupReport` | `scratch.group_reports()` | Per group: members, arrived, `ready`, progress, blocked, `needs_new_route` |
| `Event` | `scratch.events()` | Membership changes of this tick: `Appeared`, `Disappeared`, `Joined`, `Left`, `Moved`, `Retargeted` |
| `AgentDebug` | `scratch.debug()` | Optional. Why each order is what it is |

A `Guidance` (488 bytes) carries the order, its status and reason, the caps the pilot must keep,
what to do when it expires, and a short diagnosis that is always filled: the body that shaped or
limits the order (`limiting_kind`, `limiting_id`), the predicted closest approach to it
(`time_to_closest`, `closest_gap`), and `time_to_violation` when a conflict cannot be avoided.

`GroupReport::ready` is true when every guided member has stayed inside the group's
`ArrivalPolicy` (0.5 m and 0.10 m/s for 2 s by default). `needs_new_route` means the route
is not being flown as given (a member is outside its corridor, or the library's local detour
cannot solve it, or a slot is too near an obstacle to be held) and you must supply a new route
or target; it is raised only by members that have not arrived and is never true together with
`ready`. A slot beside an obstacle is fine as long as it is at least the required separation plus
the hold allowance from its surface (2 m with the defaults; allow a little more, a slot within
a few tenths of that limit can stall short and is then reported the same way). A corridor is advisory: a member
whose way round an obstacle lies outside it flies that way, with `Status::Valid` and
`Reason::RouteBlocked`, and `needs_new_route` stays up from the tick the detour is planned until
the member is back inside. Anything members must stay out of has to be a `Contact`.

## Rejected or committed

A tick is either rejected as a whole or committed with an order for every agent. The two are kept
apart on purpose.

**Rejected** (`Result::committed == false`): nothing is written to `output`, `next` is assigned
`previous`, the workspace's reports stay as they were. The orders already with the pilots remain
in force and run out into their own stop. `Result` names the first problem, the entity and its
id; `validate()` lists up to 32 of them without stepping.

| `TickStatus` | Causes |
|---|---|
| `InvalidInput` | A NaN or infinity. `dt` not positive, or different from the Memory's. Tick not after the Memory's. Seed or frame revision changed. Memory of another version. `previous` and `next` the same object. Snapshot too old. Latency beyond four coordination ticks. An id equal to `no_id`, or twice within a kind. A non-unit quaternion, a non-positive radius, a proxy or route range outside its array. Any `Ability`, `Style`, `Config`, agent, group, contact or waypoint field outside its documented range |
| `CapacityExceeded` | More agents or groups than `Memory` holds. Workspace unbound or bound for smaller limits. Fewer output slots than agents. `Result::required` says what would have sufficed |

**Committed** (`TickStatus::Ok`, or `Degraded` when some agent or group is not `Valid`): every
agent has a bounded order whatever its status. Everything that is not in the table above is
handled here, per agent:

| Situation | Status | The order |
|---|---|---|
| Nothing wrong | `Valid` | What the group asks, checked |
| `Uncontrolled`, `Excluded`, authority 0, pilot reports `NoControl` | `NoControl` | `OrderKind::None` |
| Off its station for a body that is passing through it, keeping an old rest velocity, or no progress for 2 s | `Waiting` | Safe |
| Pilot saturated, low achieved acceleration, off the planned path | `LimitedAuthority` | Planned with reduced limits |
| The group's track is older than `max_target_age` | `StaleTarget` | Keeps its motion under protection |
| Unknown group, anchor not in the snapshot, `Frame::valid == false` | `MissingTarget` | The same. A missing target is never replaced by the origin |
| No progress for 15 s | `Blocked` | Safe; `host_assist` is set |
| Coincident centres, separation already lost, no attainable manoeuvre keeps the gap | `UnavoidableConflict` | The best bounded response: an attainable acceleration within the cap. `host_assist` and `time_to_violation` are set |

Statuses are listed in ascending severity; when several apply the most severe is reported and
`Reason` says why. `describe()` gives a string for every enumerator.

Measured, in acceptance case A05, on the 30-drone scene at 12 s: ten kinds of bad snapshot were
each rejected with no order written and the Memory hash unchanged, and the flight then ended on
the same state hash as an undisturbed one. Three ticks rejected in a row in flight: the orders in
force carried the school, it arrived and kept 3.276 m. See [acceptance.md](acceptance.md#a05).

## Orders, and what a pilot must do

The library recommends; a pilot executes. An order is not a state to write. It describes a
**reference motion** that the pilot follows with real thrust, and that same motion is what the
library checked against every neighbour.

| `OrderKind` | Meaning | Pilot |
|---|---|---|
| `None` | Not independently flown this tick | Do not command this body on the library's behalf |
| `Coast` | The present velocity already satisfies everything | No force. Keep the inertia |
| `Velocity` | From `velocity`, accelerate at `acceleration` for `commit_time` (one coordination period), then hold the velocity reached | Follow that ramp |
| `Hold` | Keep the control point on a point that moves with the group's frame. Only issued to an agent that has arrived | Keep station on `target_position + target_velocity * t + target_acceleration * t² / 2`, with `t` counted from receipt like the rest of the timeline. The point is issued as it will be then: the slot of the snapshot, advanced by the agent's declared command latency in whole coordination periods. The order carries the group's `position_tolerance` and `velocity_tolerance` |
| `Stop` | Null the velocity relative to `rest_velocity` at `fallback_brake` | Brake so |
| `Approach` | In the corridor of a socket: go in, stay, or leave. A path of the body origin with an attitude, and a certified way out behind it in case no further order comes. Only for an agent with `docking.command` or on its way out | Follow `reference()`, attitude included, and keep following it when orders stop: it leaves |

You do not have to implement that table. `pilot.h` does:

```cpp
Reference reference(const Guidance& order, double coordination_dt, double seconds);
```

Call it at every physics tick with the seconds since the order was received. It returns whether
to thrust, the velocity to have now and its rate of change, and for a `Hold` the point to keep.
It is the one definition of what an order means: the reference host, the JetSelect pilot and the
library's own predictions all use it.

**Four rules for a pilot.**

1. **Never exceed `Guidance::acceleration_cap`.** jetselect has no acceleration limit of its
   own, so a JetSelect pilot keeps the cap by following the reference, not by aiming at a far
   setpoint. [design.md](design.md#8-order-kinds-and-jetselect) has the mapping and what the
   obvious mappings measured (a stepped velocity goal peaks at 7.5 to 13.1 m/s² on the fixture's
   drone, against a 2 m/s² scene limit).
2. **Stay within `Config::safety.tracking_tolerance` of the reference** (0.25 m by default). In
   A01 the JetSelect bodies were 2.3e-13 m from it at most.
3. **Execute the expiry branch when the order runs out.** An order is valid until
   `valid_until_tick`: one coordination period plus `Config::safety.order_grace_ticks` (default 1),
   so 0.10 s at 20 Hz. After that, with no newer order, brake to `rest_velocity` at
   `fallback_brake` and stay there. `reference()` does this by itself and sets `expired`, then
   `at_rest`. This branch is exactly the contingency the library certified, which is why a late
   or rejected coordination tick is safe.

   **`expired` does not mean stale.** A `Stop` is that same branch from second 0, and the
   library may issue one whose validity has already run out: `issued_tick == valid_until_tick`.
   `reference(order, dt, 0.)` then returns `expired = true` on the very tick the order arrived.
   That is a fresh order and must be flown: brake to `rest_velocity` at `fallback_brake`, now.
   Judge freshness by `issued_tick` against the tick of the snapshot you last had answered,
   never by `expired`. (An order of kind `None` is stamped the same way; it asks for nothing.)

   ```cpp
   // order.kind == OrderKind::Stop, issued_tick == valid_until_tick == 7, received at tick 7
   const Reference r = reference(order, 1. / 24., 0.);   // r.expired == true, r.thrust == true
   fly(r.velocity, r.acceleration);                      // the brake; do not discard as stale
   ```
4. **A newer order replaces an older one at once.**

Measured on one order: issued at tick 10 with `dt` 0.05, valid until tick 12. `reference()` ramps
at 1.8 m/s² for 0.05 s, holds until 0.10 s, then brakes at 1.7 m/s² and reports `at_rest`.

"Stopped" always means at `rest_velocity`. For a `Hold`, the order also names the group, the
anchor and the slot offset in the anchor's axes (`target_offset`), so a pilot with fresher anchor
data can recompute the point itself.

Attitude is the pilot's in release A. `Guidance::has_orientation` is never set.

### Execution feedback

Fill `Agent::feedback` from what the pilot reports and the library adapts:

- `PilotStatus::Saturated`, an achieved acceleration below 60 % of the order, or a realised
  position more than half the tracking tolerance from the planned one (and more than 1e-6 m,
  whatever the tolerance), each multiply that agent's
  authority scale by 0.8 (floor 0.25). It reports `LimitedAuthority`, asks for less, brakes earlier
  and flies slower. After 1 s without such a tick the scale recovers by 2 % per tick.
- With sockets in the snapshot that is the first choice and not the last word: orders that got lost
  look the same as missing thrust. When every plan with the lowered scale is a conflict, the agent is
  planned with what its `Ability` declares, and brakes with all of it.
- A pilot is not judged during the `response_time` its `Ability` declares.
- `stopping_distance`, when given and longer than `max_braking` promises, replaces it in planning.

This makes the snapshot part of the contract: positions and velocities must be the realised ones.
A snapshot that repeats an old position while reporting a velocity looks like a drone off its
plan, and is derated.

## Memory

`Memory` is a plain, trivially copyable value. It holds everything the library carries from one
tick to the next, and no pointer.

| You want | Do |
|---|---|
| Start, or reset | `Memory{}`. Every agent then counts as newly appeared and no plan is certified yet, so a start that is already too close is reported as `UnavoidableConflict` on the first tick |
| Step | Pass last tick's `next` as `previous`. Two objects that you swap will do |
| Save | Copy it |
| Restore, roll back | Copy it back. Same build and same inputs afterwards give identical orders and Memory |
| Compare | `operator==`, or `hash(memory)` |
| Move the origin, or change the frame velocity | `rebase(memory, {translation, velocity, new_revision})`, then send `Clock::frame_revision = new_revision` from the next snapshot on |

- **Size:** `sizeof(Memory)` is 384,056 bytes at the default capacity of 256 agents and 32 groups,
  about 1.5 kB per agent, a third of it for release B. Keep it off small stacks.
- **Capacity** is fixed at compile time by `FLIGHTWEAVE_MAX_AGENTS` and `FLIGHTWEAVE_MAX_GROUPS`.
  Every translation unit of a program must agree on them; the CMake target exports them.
- **Version:** a Memory with another `memory_version` is rejected, never reinterpreted. Old saves
  are not migrated in this release.
- **Rebasing:** Memory caches a few positions and velocities in the reference frame. `rebase()`
  moves them together. A snapshot whose `frame_revision` differs from the Memory's is rejected
  (`Problem::FrameMismatch`), so a forgotten rebase cannot mix frames silently. You move your own
  bodies, slots, contacts and orders in force.
- **Config** may change on any tick without a reset. A change that tightens a clearance can put
  agents into a reported conflict until they have opened the new distance.
- The fields are documented for trace tools. Treat them as read-only.

## Workspace and capacity

The library never allocates. You reserve one block per world, once:

```cpp
const Limits limits{.agents = 30, .groups = 1, .contacts = 2};
std::vector<std::byte> storage(workspace_bytes(limits));
Workspace workspace;
workspace.bind(storage, limits);   // false if the block is too small
```

`workspace_bytes(limits)` = 4096 + 3072 per agent + 768 per group + 384 per contact + 64 per
proxy sphere.

| Limits (agents / groups / contacts / proxy spheres) | Bytes |
|---|---|
| 2 / 0 / 0 / 0 | 10,240 |
| 30 / 1 / 1 / 0, the school | 97,408 |
| 256 / 32 / 64 / 256 | 856,064 |

- The size depends on counts you control and never on how crowded a scene is. No tick is rejected
  because agents came close together, and no neighbour is ever dropped.
- The workspace must be bound for at least as many agents as `previous` holds, because each one
  that left is reported as an event.
- When something is too small the tick is rejected with `CapacityExceeded`, and
  `Result::required`, `required_workspace_bytes` and `required_output` say what to provide.
- A workspace carries nothing from tick to tick except the reports of the last committed step.
  One workspace may serve several worlds in turn.
- The one bounded table is each agent's memory of passing sides (8 entries). A side is a
  preference; when one is forgotten it is counted in `Result::side_evictions` and every neighbour
  is still checked.

## Debug records

Off by default. Give the workspace a sink and `step` fills one `AgentDebug` (512 bytes) per
guided agent:

```cpp
std::vector<AgentDebug> sink(agent_count);
workspace.set_debug_sink(sink);            // or set_debug_sink(sink, 107) for one agent
// after a committed step: workspace.debug()
```

A record has the preferred velocity and its parts, the candidate chosen and its tier, the
limiting body and the check the preferred manoeuvre failed, preferred and selected closest
approach, the stall stage, and a bit mask of what changed since the last tick. Turning it on, off
or filtering it cannot change an order: the acceptance runs produce the same state hash with and
without it. A sink that is too small truncates and counts (`debug_dropped()`); it never rejects a
tick. [tuning.md](tuning.md#reading-a-debug-row) explains the columns.

## Determinism

What is guaranteed, and how it was checked:

| Guarantee | Evidence |
|---|---|
| Same build, same inputs, same Memory: identical orders and Memory, bit for bit | A05: saved at 12 s and replayed, 2574 physics ticks and 859 coordination ticks compared, identical |
| Results do not depend on the order of the input arrays | A05: arrays shuffled every tick, 3294 ticks identical. Also A03 and A04 |
| Results do not depend on the render rate, given a fixed-step accumulator in the host | A05: 24, 60 and 144 Hz render loops, identical |
| Debug and tracing change nothing | State hashes equal with and without |
| No per-tick randomness | Variation is a hash of (seed, id), recomputed, never stored |

The limits:

- **Across compilers and CPUs, results agree to tolerance only.** The decision path uses `+ - * /`
  and `sqrt` and is built with `-ffp-contract=off`, and on this machine GCC and Clang produce the
  same state hashes for A01. That is an observation, not a promise.
- **A moved origin changes results by rounding.** Only differences of positions are used. With the
  origin moved by (100000, −200000, 30000) m the A01 relative paths differed by 2.5e-8 m at most,
  and by 2.8e-8 m when it was moved in flight with `rebase()`. The documented tolerance is 1e-6 m
  for shifts up to 1e5 m. A discrete choice sitting exactly on a tie could amplify the rounding;
  none did in this scene and nothing guarantees it for another.
- **`dt` and `seed` are fixed for the life of a Memory.** The library sees coordination ticks
  only; the fixed step is yours to keep.
- **A different `FLIGHTWEAVE_MAX_AGENTS` is a different build.**

`hash(memory)` and `hash(orders)` are the canonical state and command hashes for replay tests.
Neither is cryptographic.

## Docking

Release B. A host without sockets needs none of it: leave `Snapshot::sockets` empty and every order
is what it was. The rules are in the comments of `docking.h` and `assign.h`, the reasons for them in
[design-b.md](design-b.md).

**What the host does**, tick by tick:

1. Describe the sockets (`Snapshot::sockets`: owner, pose and outward axis in the owner's axes,
   funnel, tolerances, state), the owner's attitude, `angular_velocity` and, if it manoeuvres, its
   accelerations, and what the drone can turn (`Ability::turn_rate`, `turn_acceleration`). Bind the
   workspace with `Limits::sockets` and `Limits::docking` above 0.
2. Ask `assign()` who should go where, whenever you like. It proposes and changes nothing.
3. Commit: `agent.docking = {socket, DockingCommand::Approach}`. A drone that is not let in yet waits
   outside and says why (`SocketTaken`, `CorridorTaken`, `OwnerCrowded`, `NoWayOut`, `SpinTooFast`),
   with who in `limiting_id`. A member whose slot is in the way reports `MakingRoom` and flies aside;
   do not take it for stalled. One without a goal is not moved: give it one if it is named.
   `assign()` does not know of `NoWayOut`: it keeps the drone at a socket that `step()` refuses. If
   the reason stands for longer than you will wait, add a `PairCost` of `infinity` for that drone and
   socket to `MatchPolicy::pairs`, and take it back when the owner turns more slowly.
4. Fly the orders. `Approach` orders are steered by the body origin and carry an attitude;
   `reference()` gives both.
5. At `Phase::ReadyToLatch` latch it: set the drone's state to `Excluded` and keep `docking.socket`.
   Nothing happens until you do; ready stays true while it is true. Now it gets the order `None` and
   its body is yours.
6. To let it go, set the command to `Withdraw` and wait for `Phase::ReadyToRelease`; until then
   `reason` and `limiting_id` say what is in its way. It holds for the next snapshot only. Then set
   the state back to `Active`, with the velocity its seat has. Do wait for it: a drone let go without
   the grant has no way out that is clear of the others, and they have to dodge it.
7. To call it back before the latch, set the command to `Withdraw` or `None`, at any depth. Without a
   group and a destination it stays beside the owner while the command is `Withdraw`.

`GroupReport::ready` is true only when `required_missing` and `unmatched` are 0 as well.

```sh
build/examples/flightweave_school --case b01     # a socket that turns, from commit to release
build/examples/flightweave_school --case b02     # six drones, four seats, one of them shut
```

`host/src/docking.cpp` is a complete host of this kind. There is no assembly adapter (release C). What
docking does not do is in [limitations.md](limitations.md) and [design-b.md](design-b.md#15-known-risks).
