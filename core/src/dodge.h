// Internal, release B. Module "dodge": whether an agent beside the owner of a socket, outside S,
// can get out of the way of the bodies nobody guides, and where to.
//
// A way out of a corridor ends in a brake: at rest beside the owner. Judged by that alone every way
// out leads in front of a body that comes over the owner, and the socket looks no worse. But an
// agent that has left S is an ordinary one, and goes on from there. What that is worth is asked
// here: a fixed set of plain manoeuvres, each flown to its end against every body, and the best of
// them counts.
#pragma once

#include "model.h"

namespace flightweave::detail {

// The agent when it may begin, and what it has to stay clear of.
struct DodgeStart {
    std::uint32_t agent = npos;  // index into World::agents: its limits, its radius
    std::uint32_t owner = npos;  // index into World::contacts
    RigidState owner_now{};      // at the decision instant
    double keep_out = 0;         // m, S (DockView::keep_out)
    double since = 0;            // s from the decision instant
    Vec3 position{};             // m, then
    Vec3 velocity{};             // m/s, then
};

struct Dodge {
    // m. The least there is, beyond what has to be kept, from `since` until dodge_horizon after it:
    // from every contact but the owner and every agent nobody guides, required_gap(). What is
    // nearer than that at the decision instant has to come no nearer. The owner counts only where
    // the manoeuvre goes into S, or deeper into it: by how far (negative).
    double room = 0;
    // m. Where the manoeuvre ends, beside an owner that keeps its velocity: the place less the
    // owner's, once at rest with it.
    Vec3 place{};
    BodyRef body{};  // who comes nearest, or the owner; None without any
};

// s: as far as corridor_forecast() looks.
constexpr double dodge_horizon = 100.0;

// The best of: brake to rest beside the owner; and, in each of 13 directions (out along the line
// from the owner's centre, 8 across it, 4 half way between), straight to 0.9 or 0.45 of the speed
// cap or to what is reached half way, 4, 8, 16 and 32 m far, and brake. All with the planning
// acceleration, after a delay of the latency, the response time and half a second at the velocity
// it has. Of two with the same room the first. With `enough`, the first that has that much room
// ends the search.
Dodge best_dodge(const World& world, const DodgeStart& start, double enough);

// m, the room of staying beside the owner where the agent is (its velocity taken off first), looked
// at for `seconds`; the same bodies and the same rule, but without the owner.
double room_to_stay(const World& world, const DodgeStart& start, double seconds, BodyRef& body);

// Agent `agent` has a dock, is not in a corridor, and its AgentView::give_way is what giveway.h
// says. Within the waiting radius of the owner the stand-off of that, the nearest point clear of
// the track, may be on the far side of the owner or in it, and a body that comes over the agent but
// not over its station is not seen at all. So there, when a loose body makes it give way, or would
// come too near if it stayed where it is, within traffic_dwell and the time it takes to go 16 m
// from rest to rest: to the place of best_dodge(). Asked afresh every tick, from where it is and as
// it flies now, so what it has begun is what it goes on with. The same for an agent with
// AgentView::beside. Otherwise what giveway.h said.
GiveWay refuge(const World& world, std::uint32_t agent);

}  // namespace flightweave::detail
