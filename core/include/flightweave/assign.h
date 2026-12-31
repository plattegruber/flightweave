// assign(): a one-to-one match of agents to sockets. A recommendation: it commits nothing and
// remembers nothing. The host takes what it wants of it into Agent::docking.
//
// It is a function of its own, not a part of step(): call it when the set of agents or sockets
// changes, or now and then, not on every tick.
//
//   WHO TAKES PART. Agents with docking.seeking or docking.pinned, or that hold a socket: locked
//   (FlightState::Excluded with a socket) or committed (command Approach). Sockets: all of the
//   snapshot.
//   WHAT IT MINIMISES, exactly, in this order:
//     1. the number of open required sockets left empty;
//     2. the number of agents taken from a socket that is shut (below);
//     3. the sum, in milliseconds, of the estimated arrival times of the matched agents, plus
//        MatchPolicy::keep_price for every committed pair that is broken, whether its agent
//        goes to another socket or to none, plus MatchPolicy::empty_price for every optional
//        socket left empty;
//     4. among equal sums, the list (agent of the lowest socket id, of the next, ...) that is
//        smallest, an empty socket counting as larger than any agent.
//   The sums are integers, so no rounding decides between two matches, and the array order of the
//   input never matters. (The estimates themselves are doubles, rounded to milliseconds: identical
//   for one build, like everything else in the library.)
//   WHAT IS FIXED. Each socket goes, before the match, to the agent with the best claim to it:
//   locked in it, then in its corridor, then pinned to it, then the lowest id. An agent is in the
//   corridor when Memory has it in stage Inside or Leaving of that socket and its command is still
//   Approach for it. Who loses a socket this way takes part in the match for the others and has
//   its reason: SeatLost, or PinUnusable if it was pinned.
//   SHUT SOCKETS. An occupied or closed socket is offered to nobody new. An agent committed to it
//   keeps it (of several the best claim, then the lowest id) unless an open REQUIRED socket would
//   stay empty without it; it is never moved to an optional one, however near: a seat that is shut
//   for a while does not send its agent away.
//   FEASIBLE means that every required socket is open and has an agent, or has one locked in it.
//   When it is not, AssignResult says so and marks a least cause: a set of sockets and the agents
//   that could fill them, one fewer than the sockets.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/config.h"
#include "flightweave/math.h"
#include "flightweave/memory.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave {

// Something the host knows about one pair. At most one entry per pair is used: the first of the
// largest `seconds` if there are more.
//
// It is also the way to say that step() has refused a pair. assign() knows sockets, spin and
// abilities by their numbers and does not plan a way out: an agent that step() leaves waiting at
// its station with Reason::NoWayOut is still the best match for that socket and stays matched to
// it. If the reason stands for longer than the host will wait, `seconds` = infinity for that agent
// and socket sends it to another one (and leaves this one to an agent with other abilities); take
// it back when the owner turns more slowly.
struct PairCost {
    Id agent = no_id;
    Id socket = no_id;
    double seconds = 0;  // s, >= 0, added to the arrival estimate; infinity: never this pair

    constexpr bool operator==(const PairCost&) const = default;
};

struct MatchPolicy {
    // s [0, 1e5]. What breaking one committed pair must save. Charged per pair, so two agents
    // trade sockets only if that saves twice this, and a newcomer takes a socket from an agent on
    // its way only if he is this much sooner there. It has to be larger than the estimate wanders
    // from call to call, or matches flicker.
    double keep_price = 5.0;
    // s [0, 1e5]. What an optional socket is worth: it is left empty if filling it would add more
    // than this to the sum. A required socket is worth more than any time.
    double empty_price = 600.0;
    std::span<const PairCost> pairs{};

    // m/s, > 0, or infinity. Cruise speed of the transit; the Ability share still applies.
    double cruise_speed = 4.0;
};

enum class AssignStatus : std::uint8_t {
    Feasible,          // every required socket is filled
    Infeasible,        // at least one cannot be; the rest is the best that can be done
    // Nothing was written:
    InvalidInput,      // see AssignResult::problem
    CapacityExceeded,  // scratch, `matches` or `seats` too small; see AssignResult::required_*. Or
                       // more than max_agents agents or 2^20 sockets in the snapshot
};

// Why an agent has the socket it has, or none.
enum class MatchReason : std::uint8_t {
    New,             // had none, has one now
    Kept,            // keeps the one it is committed to
    Moved,           // is better off, or more needed, at another one
    Pinned,          // the host said so
    Locked,          // is latched there
    InCorridor,      // is in its corridor, on the way in or backing out to try again: never sent
                     // elsewhere from there
    // Unmatched:
    NotEligible,     // no open socket accepts it (Socket::needs, PairCost, turn ability)
    NoSocketLeft,    // every socket that accepts it went to an agent better placed
    NotWorthIt,      // an optional socket was free, but costs more than empty_price
    // Not at the socket it was pinned to: that is missing or shut to it, or somebody with a better
    // claim has it. Match::socket is what it got instead, or no_id.
    PinUnusable,
    NotAvailable,    // Uncontrolled, no authority or no pilot, or Excluded without a socket
    // Not at the socket whose corridor it is in, because somebody is locked there or with a lower
    // id in that corridor too, or because that socket is gone. Match::socket is what it got
    // instead, or no_id.
    SeatLost,
};

// One per agent that takes part, ascending agent id.
struct Match {
    Id agent = no_id;
    Id socket = no_id;                // no_id: unmatched
    MatchReason reason = MatchReason::NotEligible;
    bool in_cause = false;            // one of the agents of the least cause
    // s. The estimated time until it is ready to latch, as if it flew alone: other traffic and
    // the queue for the corridor are not in it, so with company it is a lower estimate, not a
    // promise. infinity when unmatched, or when it holds a seat step() would not take it to (pinned
    // against its abilities, or the owner is gone). 0 when locked.
    double arrival_alone = infinity;

    constexpr bool operator==(const Match&) const = default;
};

// Why a socket is filled or empty.
enum class SeatReason : std::uint8_t {
    Matched,           // an agent is on its way, or is to be
    Locked,            // an agent is latched in it
    // Empty:
    Occupied,          // SocketState::Occupied (or the agent committed to it waits outside)
    Closed,
    OwnerMissing,      // its owner is not in the snapshot
    NoEligibleAgent,   // nobody who takes part may have it
    TooFewAgents,      // the agents that could fill it are fewer than the sockets that need
                       // them: in_cause marks both sides
    LeftEmpty,         // optional, and not worth an agent's time
};

// One per socket of the snapshot, ascending socket id.
struct Seat {
    Id socket = no_id;
    Id agent = no_id;             // matched to it, committed to it while it is shut, or locked
    SeatReason reason = SeatReason::NoEligibleAgent;
    bool missing = false;         // required and not filled
    bool in_cause = false;        // one of the sockets of the least cause

    constexpr bool operator==(const Seat&) const = default;
};

struct AssignResult {
    AssignStatus status = AssignStatus::InvalidInput;
    bool feasible = false;                // == (status == Feasible); never true otherwise
    std::uint32_t match_count = 0;        // entries of `matches` written
    std::uint32_t seat_count = 0;         // entries of `seats` written
    std::uint32_t matched = 0;            // agents with a socket, locked ones included
    std::uint32_t required = 0;           // required sockets
    std::uint32_t required_missing = 0;   // of those, not filled
    // What would have sufficed; filled on every call.
    std::size_t required_scratch_bytes = 0;
    std::uint32_t required_matches = 0;
    std::uint32_t required_seats = 0;
    // InvalidInput: the first problem, as validate() names it. CapacityExceeded: what was too small
    // (Entity::Workspace is `scratch`, Entity::Output `matches` or `seats`) or too many.
    Problem problem = Problem::None;
    Entity offending_kind = Entity::None;
    Id offending_id = no_id;
};

// Scratch for `agents` agents that take part and `sockets` sockets: 4 bytes per pair, 96 per
// agent, 96 per socket and 4096. 256 by 256 needs 315,392 bytes.
constexpr std::size_t assign_bytes(std::uint32_t agents, std::uint32_t sockets) {
    return std::size_t{4096} + std::size_t{96} * agents + std::size_t{96} * sockets +
           std::size_t{4} * agents * sockets;
}

// Matches agents to sockets. `memory` is what the last step() returned (Memory{} before the
// first): it says who is in a corridor. Nothing is allocated; `scratch` may be uninitialised and
// of any alignment. Time is bounded by the counts: O(S^2 A) for S sockets and A agents.
FLIGHTWEAVE_API AssignResult assign(const Snapshot& world, const Config& config,
                                    const Memory& memory, const MatchPolicy& policy,
                                    std::span<std::byte> scratch, std::span<Match> matches,
                                    std::span<Seat> seats);

FLIGHTWEAVE_API const char* describe(AssignStatus);
FLIGHTWEAVE_API const char* describe(MatchReason);
FLIGHTWEAVE_API const char* describe(SeatReason);

}  // namespace flightweave
