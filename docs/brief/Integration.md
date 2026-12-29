# Integration contract

[Brief](README.md) · [Tests](Acceptance.md) · [JetSelect API](https://github.com/plattegruber/jetselect/blob/main/docs/api.md) · [Known limits](https://github.com/plattegruber/jetselect/blob/main/docs/limitations.md)

## One coordinated decision per tick

Use a shared snapshot across **all** groups in an interaction region. Running an isolated neighbor search per swarm would miss collisions between two groups. Support single-threaded use, independent worlds and parallel read-only inputs. Write outputs into caller-provided storage. A caller must be able to supply a conservative motion envelope without linking JetSelect.

Illustrative C++ shape, with names and containers left to the implementer.

```cpp
namespace swarm {
    Result step(const Snapshot& world, const Config& config,
                const Memory& previous, Memory& next,
                Workspace& scratch, std::span<Guidance> output);

    MatchResult assign(std::span<const Candidate> candidates,
                       std::span<const Socket> sockets,
                       const MatchPolicy& policy, Workspace& scratch);

    // The optional JetSelect target provides the assembly adapter.
}
```

| Input | Required meaning |
|---|---|
| Clock and frame | Tick index, fixed dt, seed, coordinate origin or frame revision, snapshot freshness. Positions in metres, time in seconds, angles in radians, doubles for geometry. |
| Agent | Persistent ID, optional group, body-origin position and velocity, body-to-reference unit quaternion, angular velocity in reference axes, collision proxy, control point, preferred spacing, priority and flight state. |
| Ability | Max speed, achievable acceleration and braking, turn response and command latency. Support direction-dependent conservative limits or candidate evaluation. Report temporary loss of control and degraded performance. |
| Group | Stable ID, destination or leader track, route, slot offsets, movement style, formation frame, arrival policy. Caller supplies allowed corridors and constraints. |
| Contacts | Geometry, stable IDs, pose, predicted motion or timestamped constant-velocity assumption, margin, cooperation and right of way. Include nonmembers, player traffic and attached bodies. |
| Previous execution | Realized position, velocity, optional achieved acceleration and pilot status. Track persistent saturation and stopping distance when available. |

Use a nonrotating local reference frame, optionally translating with the fleet. Define quaternion order and handedness explicitly. In the fixtures, rotations are active, right-handed, quaternion order w,x,y,z. Handle Unreal centimetres and coordinate conventions once at the boundary. Test vector, orientation and angular velocity round trips. Rebasing must transform cached positions and targets together or invalidate them explicitly. Never use camera position or visibility to decide physics.

| Output | Required meaning |
|---|---|
| Per independent agent | Stable ID, one unambiguous order kind and its fields. Examples include target velocity, go to moving control point, match velocity, requested orientation, hold relative to anchor, yield or no independent control. Include speed cap, target ID and validity tick. |
| Per group | Readiness, progress, unmatched members, blocked corridor and whether a new host route is needed. |
| Status | Distinguish valid guidance, limited authority, waiting, blocked, unavoidable conflict, stale or missing target, invalid input and capacity exceeded. Identify offending IDs. Never treat a missing track as world origin. |
| Optional debug detail | Preferred and selected velocities, limiting neighbor or obstacle, predicted closest time and gap, requested versus achievable change, chosen slot, reassignment reason, and current phase. Disabled by default. |

A zero velocity in the reference frame is a poor way to hold beside a moving vessel. A hold should specify the reference and point. Stale orders must expire. Define which failures return a bounded recovery recommendation and which reject the snapshot with no new commands. A rejected tick must leave the last committed state intact.

## JetSelect integration

1. Compute preferences from the common snapshot. Treat route, clearance and maneuver constraints as higher priority than flock style. Check stopping distance relative to moving traffic. Preserve useful inertia when already coasting.
2. Return guidance. The host pilot maps cruise to `Translation::velocity`, approach to `Translation::go_to` with an updated target and hull `control_point`, or velocity matching to `Translation::match`. Express attitude explicitly for precision work. Use the ship's actual local frame.
3. Run `jetselect::step` once per independently flown body on the physics clock. Keep JetSelect memory per body. The host applies the returned forces exactly once and feeds actual results into the next snapshot. With slower coordination updates, bound command age, advance moving targets every physics tick and re-evaluate risks between updates.
4. If execution saturates, reduce the next maneuver demand, start braking earlier or request more room. Record infeasible orders. Never assume that requesting a velocity sets it instantly. A constant-velocity neighbor model needs an uncertainty allowance for turns or missed updates.

For a socket at local offset **r**, use its actual world position and velocity. For an origin with position **p**, velocity **v**, orientation **R** and angular velocity **ω**, these are **p + Rr** and **v + ω × Rr**. Use the same convention for the drone shoe. Match the two points and their axes before reporting readiness.

## One controller per body

| Host-confirmed state | Independent drone pilot | Small jets | Big engine | Who controls motion |
|---|---|---|---|---|
| Parked | Suspended | Off | Off | Home vessel |
| Escort, transit, approach, detached return | Active | Available | Off | Drone pilot |
| Shoe locked, source holding | Suspended | Off | Off | Source host |
| All required locks confirmed, host released | Suspended | Off | Available on demand | Payload pilot |
| Receiving host captured, before drone unlock | Suspended | Off | Off | Receiving host |

The swarm coordinates. The **tank is a persistent vessel** with a pilot that wakes at release and sleeps on confirmed capture. A locked drone supplies thrust only. Its pilot resumes after physical unlock. Match each handoff's pose, linear and angular velocity, including the velocity at an off-center mount. Preserve drone ID, fuel, heat and home. Commit transitions on a tick boundary before issuing orders. Never integrate both parent and attached children.

For the optional adapter, given the payload mass properties and a list of locked units with rigid poses in payload axes, return the combined mass, center of mass, full inertia about that center, a JetSelect ship and stable engine bindings. Rotate each inertia tensor before applying the parallel-axis theorem. Include every installed unit's mass even when a main is inhibited. Transform each main's position, force direction and gimbal axes. Respect caps and plume exclusions. Bind by physical drone ID and nozzle ID, with a canonical order independent of registration order.

**One installed drone contributes one solver slot.** No small jet enters the assembly layout. Twelve installed drones mean one 12-engine solve. During independent flight the current individual hardware file has 16 small jets plus a disabled main. An inactive main can still occupy a slot in its own definition. Preserve the solver's per-outlet memory by stable identity or explicitly reinitialize it on layout change. Return a capacity error before release if the layout will not fit.

Analyze the requested maneuver at the required orientation, including braking, combined force and torque, and blocked exhaust. `analyze` and `authority` are useful inputs. A requested leg needs enough authority to execute it and stop. A deficient layout must produce a diagnostic and cannot be recommended for that leg. The host owns the actual release decision.

## The Loom integration story

1. Lantern asks Argosy for fuel. Argosy reserves a full tank, a return seat and service windows. The drone manager recruits two disjoint crews from standby and loanable Skate escorts. It accounts for scheduled work and the trip home. These decisions stay in Loom.
2. The library receives the two groups and all traffic together. Crew A converges on Argosy. Crew B converges on Lantern. Each drone leaves from its real location. The library recommends approaches and slots. The host controls latches.
3. Once released, the two tank pilots fly independently. Treat the tanks as two moving bodies with the drones included in their clearance geometry. Only one assembly may occupy a given port corridor. A waiting tank holds off the moving port until the outbound one clears it.
4. The hosts capture the tanks. Drones detach, leave their groups and return to the current locations of their homes. An ungrouped drone may still be busy. Only the manager can mark it available again.

## Reproducibility

Use an explicit seed, fixed clock, stable tie-breaking by ID and deterministic reduction order. Avoid pointer addresses, wall clock, unordered iteration and global random state. Persist assignment history, neighbor preferences, timers and any random stream or reconstruct them from stable inputs. Document restoration, version compatibility and reset semantics. On the same build and inputs, require identical ordered decisions after save/restore. Cross-platform comparisons use stated tolerances.

Reserve memory at initialization. Keep the steady-state coordination path free of per-agent heap allocation. Publish limits and required scratch sizes. Never silently drop neighbors, agents, constraints or commands. Profile before choosing threading, spatial indexing or a fixed neighbor cap.
