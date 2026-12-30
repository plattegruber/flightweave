// Guidance: one unambiguous order per agent per coordination tick.
//
// The library recommends; a pilot executes. An order is not a state write: it describes a
// reference motion the pilot is to follow with real thrust, within the caps the order
// carries. The same reference motion is what the library checked against every neighbour,
// and pilot.h evaluates it, so library and pilots cannot disagree about what was meant.
//
// TIMELINE of an order, in seconds since the pilot received it (dt is Clock::dt):
//
//   [0, commit_time)              accelerate at `acceleration` from `velocity`   (Velocity)
//   [commit_time, expiry)         hold the velocity reached                      (Velocity, Coast)
//                                 or keep station on the target point            (Hold)
//   [expiry, ...)                 EXPIRED: null the velocity relative to `rest_velocity` at
//                                 `fallback_brake`, then keep `rest_velocity`
//
// An Approach order (release B) has two more stages, because next to a turning body neither
// holding a velocity nor braking keeps clear of it. All of it is a motion of the BODY ORIGIN,
// starting at `position` with `velocity`, constant acceleration by constant acceleration:
//
//   [0, commit_time)              `acceleration`
//   [commit_time, expiry)         `coast_acceleration`: along with the turning body
//   [expiry, expiry + retreat_time)   EXPIRED: `retreat_acceleration`, out of the corridor
//   [expiry + retreat_time, ...)  brake to `rest_velocity` at `fallback_brake`, and keep it
//
// This is, second for second, the path that was certified. (Ability::response_time is no part of
// it: the way out holds for a retreat that begins that much later, too.)
//
// and the attitude is `orientation` turning at `angular_velocity` from second 0 on, through every
// stage: the shoe must not swing while it is near the socket.
//
//   expiry = (valid_until_tick - issued_tick) * dt
//
// A newer order replaces an older one at any moment. A pilot that has no unexpired order
// executes the last order's expiry branch; that branch is exactly the contingency the library
// certified when it issued the order, so a late or rejected coordination tick is safe by
// construction. A Stop order is the expiry branch from second 0.
//
// "Stopped" always means at `rest_velocity` (the group frame's velocity), never at zero in
// the reference frame, so an escort that brakes stays with its leader.
#pragma once

#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave {

struct Guidance {
    Id id = no_id;  // the agent
    OrderKind kind = OrderKind::None;
    Status status = Status::NoControl;
    Reason reason = Reason::None;
    Phase phase = Phase::Inactive;
    // True when the library wants help: Status::Blocked or UnavoidableConflict.
    bool host_assist = false;

    // --- Coast, Velocity, Stop: the reference motion of the body origin, reference frame.
    // m/s. Velocity at second 0: the realised velocity of the snapshot, plus what earlier
    // orders still in flight (command latency) will add before this one takes hold.
    Vec3 velocity{};
    // m/s^2. Constant during the commit; zero for Coast and Stop. Never above acceleration_cap.
    Vec3 acceleration{};
    // s. Length of the commit: Clock::dt for Velocity, 0 otherwise.
    double commit_time = 0;

    // --- Hold: the point to keep, as it is when the order takes hold: sampled at the snapshot
    // instant and advanced by the command latency the agent declared (in whole coordination
    // periods, as it is planned), so without latency it is the point of the snapshot. The
    // pilot advances it every physics tick from the moment of receipt, like everything else
    // on the timeline: position + velocity * t + acceleration * t^2 / 2.
    Vec3 target_position{};      // m, reference frame, where the control point belongs
    Vec3 target_velocity{};      // m/s, includes the frame's w x r at the slot
    Vec3 target_acceleration{};  // m/s^2 feedforward
    // m. The slot offset in the anchor frame's axes, so a pilot with fresher anchor data can
    // recompute the point itself: anchor position + R * target_offset.
    Vec3 target_offset{};
    double position_tolerance = 0;  // m, from the group's ArrivalPolicy
    double velocity_tolerance = 0;  // m/s

    // --- Every kind but None.
    // What the agent is heading for or holding on: its group, and the agent or contact that
    // group's frame is anchored to, if any. no_id / Entity::None when there is none.
    Id group = no_id;
    Entity anchor_kind = Entity::None;
    Id anchor = no_id;
    // m, body axes. Echo of Agent::control_point: the point the target fields refer to.
    Vec3 control_point{};
    // m/s. Largest speed relative to rest_velocity that this order asks for or allows (Hold:
    // largest speed of closing on the target point). It is the cruise speed in force (the
    // smallest of Style::cruise_speed, Waypoint::speed_cap, the Ability share and the leg
    // cap), raised to what the reference motion of this order reaches where that is more.
    // The cruise speed binds what the agent would like to fly, not how it gets out of the
    // way: avoidance may use the Ability's whole planning speed, and a start faster than
    // cruise is slowed, not cut. So the reference never exceeds the cap of its own order,
    // and a pilot may enforce it.
    double speed_cap = 0;
    // m/s^2. The pilot must not exceed this. jetselect has no acceleration limit of its own,
    // so a jetselect pilot enforces it by following the reference motion, not a far setpoint.
    // It is the largest of the planning acceleration, the planning share of the braking (a
    // commit against the motion may use it) and fallback_brake, so neither `acceleration`
    // nor the expiry branch ever exceeds it.
    double acceleration_cap = 0;
    // m/s and m/s^2. The expiry branch; see the timeline above.
    Vec3 rest_velocity{};
    double fallback_brake = 0;
    // Validity. issued_tick is the Clock::tick of the snapshot the order answers.
    Tick issued_tick = 0;
    Tick valid_until_tick = 0;

    // Requested attitude, for an agent on its way to a socket or from one; otherwise attitude is
    // the pilot's. Unit quaternion, body axes to reference axes, at second 0 of the timeline;
    // from there it turns at angular_velocity. Set on Velocity, Coast, Hold and Stop orders too
    // (the agent turns on its way to the staging point), always on Approach.
    bool has_orientation = false;
    Quat orientation{};

    // --- Short diagnosis, always filled for guided agents.
    // The agent or contact that shaped or limits the order; Entity::None if nothing did.
    Entity limiting_kind = Entity::None;
    Id limiting_id = no_id;
    // s and m. Predicted closest approach to it for the chosen order: time from the snapshot
    // instant, and surface gap with the proxies as given (no margins or tolerances removed).
    // infinity when nothing is near.
    double time_to_closest = infinity;
    double closest_gap = infinity;
    // s. When the required clearance is predicted to be lost. Finite only for
    // Status::UnavoidableConflict.
    double time_to_violation = infinity;

    // --- Release B. All zero, and no part of hash(), in an order that has neither an
    // orientation nor the kind Approach.
    Vec3 angular_velocity{};  // rad/s, reference axes; with has_orientation
    Id socket = no_id;        // the socket this order is about; Approach, and on the way to one
    // Approach only. For this kind target_position, target_velocity and target_acceleration are
    // those of the SOCKET at second 0 (where the control point belongs in the end, not now),
    // target_offset is Socket::position, and the two tolerances are the capture tolerances.
    Vec3 position{};              // m: the body origin at second 0
    Vec3 coast_acceleration{};    // m/s^2
    Vec3 retreat_acceleration{};  // m/s^2; its size is at most fallback_brake
    double retreat_time = 0;      // s; 0: outside, the expiry branch is that of release A
};

}  // namespace flightweave
