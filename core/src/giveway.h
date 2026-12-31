// Internal. Giving way: leaving a station that lies in the way of a body which will not go
// round it.
//
// Selection looks only a few seconds ahead for an agent that stands still in its frame: the
// intent check over the pair's anticipation time (a reaction time plus the time to brake the
// closing speed, and standing still has none to brake), the stop check until traffic_dwell
// after rest. That is the time it takes to stop. It is not the time it takes to get out of
// the way, which for an agent on station is a flight from rest across the whole keep-out of
// the body that is coming: 17 s for a 30 m vessel. And every intent of an agent near its
// station ends on that station (path.h, IntentStop), so no candidate so much as means to
// leave. An agent on station in the way of an announced, constant track therefore stayed
// until 4 s before contact, reported a conflict as unavoidable that 20 s earlier was not,
// and was hit when the body was large or the agent weak.
//
// So the question is asked where the agent's goal is made, and early. For the station of
// every guided agent with a goal, each body that moves relative to that station and will not
// go round it is looked at:
//
//   - a contact that moves relative to the station (an obstacle at rest in the frame is the
//     detour's and check I's business);
//   - an uncontrolled agent that does;
//   - a guided agent of a group with another rest velocity that keeps station there (Memory:
//     holding) and that this agent yields to: the one with the higher priority keeps its
//     station, at equal priority the one with the higher id. An agent that is flying goes
//     round by itself.
//
// With p and u the body's position and velocity relative to the station, the body is within
//
//     rho = body radius (grown to the time of closest approach, hold allowance included)
//           + agent radius + required gap
//           + max(comfort_margin + closing_time_margin |u|, 10 sweep tolerances)
//
// of the station from t_in to t_out, the roots of |p + u t| = rho. The station is given up
// for that body when the two can meet there and it is time to go:
//
//   - t_out > 0 and t_in <= max_horizon;
//   - the agent could be on station before the body has left: the straight distance at the
//     speed cap is no more than t_out + traffic_dwell;
//   - t_in <= anticipation_min + traffic_dwell + 1.5 T, with T the time to fly the
//     displacement d from rest and stop: at the planning acceleration a up to
//     c = min(speed cap, style cruise, leg cap for a leg of d), then the arrival brake b,
//         T = (d - c^2/2a - c^2/2b) / c + c/a + c/b,   or sqrt(2 d (a + b) / (a b))
//     when c is not reached. An agent that is not holding has 2 s more: once it has begun to
//     leave, noise in a track does not send it back.
//
// The body that reaches the station first decides (ties: agents before contacts, ascending
// id). The target is then the STAND-OFF point, the nearest point at rho from the body's
// track line:
//
//     station + n (rho - n . (station's offset from the line))
//
// n is the unit vector across the track on the side the agent is on if it is further from
// the line than the station is (it is already leaving, or arriving from that side), else on
// the station's side, else (the station on the line itself) the agent's lateral axis made
// perpendicular to the track, else hashed (channel::give_way). The stand-off moves with the
// station (the target's velocity and acceleration are kept).
//
// Everything downstream sees the stand-off as the target: the preference flies the arrival
// curve to it, intents stop there, the leg (and so the cruise cap) is the way to it. It is
// not a station: no Hold is offered there, the agent is not `arrived`, and the stall ladder
// is not run. The order says Status::Waiting with the reason for the body. When the body
// has gone by (t_out <= 0) the target is the station again.
//
// Not for the owner of the socket an agent is bound for, nor, if a contact has sockets (release B),
// for one that the station turns with: such a station moves relative to its centre and nothing is
// coming. Without sockets nothing about that has changed: the owner of a turning station near it
// counts as a passing body.
//
// What this is not. It is a preference, like the detour: every candidate is still checked
// against every body, and nothing here enters a check. The stand-off is the nearest point
// clear of ONE track: it may lie in the way of a second body, on a neighbour's berth or in
// an obstacle, and then the agent goes as far as selection lets it. A body that turns onto
// the station late is answered late. An agent without a goal has no station to leave.
#pragma once

#include <cstdint>
#include <span>

#include "model.h"

namespace flightweave::detail {

// The agents that a station may have to be given up for: those that nobody flies, and those
// that hold a station themselves (above). Writes their indices to the front of `out`, which
// has room for all agents, in ascending order and returns them. The same for every agent.
std::span<const std::uint32_t> list_movers(const World& world, std::span<std::uint32_t> out);

// Whether agent `agent` gives up its station this tick, and for what; `movers` is what
// list_movers() says of this tick, and the contacts are looked at besides. Reads the agents'
// kinematics, planning limits and the agent's own (undisplaced) target, the contacts, and
// Memory as it was carried into the tick; writes nothing.
GiveWay give_way(const World& world, std::uint32_t agent,
                 std::span<const std::uint32_t> movers);

// Makes the stand-off the agent's target (with `room` or `refuge` its velocity and acceleration
// come on top of the target's) and ends its hold (it is leaving its station, so a
// remembered Hold plan is flown out from where the body is; path.h, remainder_path).
void apply_give_way(AgentView& agent, AgentMemory& memory);

}  // namespace flightweave::detail
