// Internal, release B. Module "room": the room a docking needs beside its owner, who has to leave
// it, and where he goes meanwhile.
//
// A docking needs more than the place of the drone. It needs, at the same time,
//   the owner's grown sphere   the owner as large as the drone will make it (dock.h, the size)
//   the way                    the axis from the seat to the staging point, and the way out: what
//                              the drone flies if orders stop anywhere on the axis. That one does
//                              not stay on the axis of an owner that turns. It leaves along it,
//                              keeps the speed the turning gave it, and ends beside where the axis
//                              is by then: 16 m from it at a vessel like the cassette at 0.1 rad/s.
// Whoever holds a station in there is led out of ALL of it, by the shortest way there is, sideways
// or outward, to one place, and stays there until the room is not needed any more. Before, he was
// led straight outward, out of the sphere alone: from a slot near the axis that is to the place in
// front of the staging point, and beside a turning owner he was given a point that turns with it
// and the velocity of another one, and never reached it.
//
// It is a preference like release A's give_way, never a permission: every order of the one that is
// led is certified like any other. It is decided from targets, not from where bodies are, and what
// was decided is kept in Memory (AgentMemory::room_owner, room_turns, room_offset) for as long as
// it is good enough, so that noise does not send anybody from one side of a corridor to the other.
#pragma once

#include <array>
#include <cstdint>

#include "model.h"

namespace flightweave::detail {

inline constexpr std::uint32_t max_ways = 16;    // more than that at a time are not made room for
inline constexpr std::uint32_t way_nodes = 7;

// The way of one drone, reference axes, from the owner's centre at the decision instant: the axis
// from node 0 (the seat) to node 1, and the way out from node 0 over 2 and 3 to 4.
//   node 1   the staging point; for one that is not going in any more, where S is
//   node 2, 3, 4   the way out from the seat (retreat.h): one acceleration of the size of
//            Planning::retreat_push, constant in the reference axes, from the velocity of the
//            turning axis there to where the axis has the depth of S by then (3; 2 is halfway in
//            time), and the brake (4)
//   node 5, 6   where the ways out from a third and from two thirds of xi end: they bend less, and
//            somebody straight in front of the axis is in those and not in the one from the seat.
// For one that is locked, 2 to 4 lie on the very way out its release is judged by (approach.h,
// way_if_let_go), which begins later than that and so ends farther out, and `margin` covers what
// the release asks for: led by less, somebody would stand where nobody is let go, for ever.
struct RoomWay {
    std::uint32_t agent = npos;    // the drone
    std::uint32_t contact = npos;  // the owner
    double reach = 0;              // m, the owner's size with this one docked
    double radius = 0;             // m, of the drone
    // m, beyond the required gap: what the way asks for. A station keeps that and a little, and no
    // less than comfort_margin.
    double margin = 0;
    std::array<Vec3, way_nodes> node{};
};

struct Rooms {
    std::array<RoomWay, max_ways> ways{};
    std::uint32_t count = 0;
    bool any = false;  // a way, or an owner that has grown: else nobody is in anybody's way
};

// The way of dock `dock`. With `staging`, from the staging point on.
RoomWay way_of(const World& world, const DockView& dock, const Planning& planning, bool staging);

// Who needs room now, docks by ascending agent id and then the locked ones:
//   one that has the turn, wanted, whose entry test was passed (DockMemory::approach_speed > 0);
//   one in a corridor;
//   one that is locked, with command Withdraw: it cannot be let go before its way out is free.
// Between two dockings in a row there is no gap: the next one has the turn and its entry test on
// the tick on which the last one is locked (grant_corridors).
Rooms collect_rooms(const World& world);

// Does the turning contact `contact` carry a point that is at `position` with `velocity` along: is
// that the velocity of the body there within static_speed_tolerance, and not at rest? To be asked
// for the guided point, not for the body origin: a slot is a place of the guided point.
bool turns_with(const World& world, std::uint32_t contact, Vec3 position, Vec3 velocity);

// Is there a socket on it?
bool has_sockets(const World& world, std::uint32_t contact);

// Leads agent `agent` out of the rooms, if its station is in one: guided, with a goal, and without
// a dock. It is asked in ascending id and writes the room_ fields of its AgentMemory.
//
// The station is IN if it is nearer than H = size + radius + required_gap + m to the centre of an
// owner that is larger than its proxy, or nearer than radius + radius of the drone + required gap +
// m to a way, m = comfort_margin (for an owner at which nobody has a way: 0.5 m, a slot that can be
// held is held). Distances from a way are taken
//   for a station that rides with the turning owner (its velocity is that of the turning body
//   there within static_speed_tolerance), in the axes of the body, also from where it would come
//   to rest if orders stopped, and, by the required gap and that little, from the axis
//   on the straight line it flies over the anticipation time: so check N sees it (select.h), and
//   with that check failed nobody is let in;
//   for one that does not turn, from everything the way sweeps in a whole turn, if the owner turns;
//   for one that moves besides, over the next 10 s.
// One place is looked for along up to 28 fixed directions and straight away from the owner and from
// each way: the nearest place that is out of all rooms, clear of other bodies and of the stations
// (or places) of the others, and, turning with the owner, no further from its spin axis than the
// agent can ride (DockingPolicy::station_share). None: it is not led, and ask_for_room() names it.
// A place that was found stays as long as it is out by H less half a metre, and as no other is
// 1.6 m nearer to the station.
//
// GiveWay with room = true: `body` is the drone, or the owner if it is only its size; the target
// moves with the owner, at the velocity the PLACE has. Status::Waiting, Reason::MakingRoom with
// that body as the limiting one, and the stall ladder does not run.
GiveWay make_room(const World& world, const Rooms& rooms, std::uint32_t agent);

// Whether body `body` stands in the way of dock `dock` now, by less than the required gap: the
// lowest agent, then the lowest contact, of the bodies that are neither this drone, nor its owner,
// nor in a corridor of it; {} if nobody. For the waiting drone, which says who it is.
BodyRef who_stands_in(const World& world, const DockView& dock);

// The body that comes through the way first, of those nobody guides, within `seconds`; {} if none.
BodyRef who_comes_through(const World& world, const DockView& dock, double seconds);

}  // namespace flightweave::detail
