// Internal, release B. Module "roster": what assign() does before and after the match itself.
// From the snapshot to a table of integers (match.h), and from the table's answer to reasons.
// assign.cpp calls these four in turn and does nothing else.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/assign.h"
#include "match.h"
#include "model.h"

namespace flightweave::detail {

// One agent that takes part, ascending id.
struct Entrant {
    std::uint32_t agent = npos;      // index into Snapshot::agents
    std::uint32_t committed = npos;  // row it is committed to or locked in; npos: none
    // Locked, InCorridor, Pinned or NotAvailable: settled before the match, and then its column is
    // forbidden throughout. PinUnusable or SeatLost: lost the seat it had a claim to; its column
    // is open, and this is the reason it is given whatever the match says. New otherwise.
    MatchReason settled = MatchReason::New;
};

struct Roster {
    std::span<Entrant> agents;           // A
    std::span<std::uint32_t> sockets;       // S, indices into Snapshot::sockets by ascending id
    std::span<std::uint32_t> settled_agent; // S, column settled into this row, or no_match
    std::span<std::uint32_t> keeper;        // S, column that may keep this shut row, or no_match
    std::span<std::int32_t> cost;           // S * A
    std::span<std::int64_t> price;          // S
    std::span<std::uint32_t> agent_of;      // S
    std::span<std::uint32_t> seat_of;       // A
    MatchSpace space;
};

// 1. Refusals: Config ranges, ids and entities as step() checks them (checks.h), MatchPolicy and
// PairCost ranges (ConfigOutOfRange, Entity::Config), a Memory step() would not read
// (MemoryVersionMismatch); not the clock, for nothing here depends on it but Clock::dt, which
// must be valid. Then the sizes: `scratch`, `matches`, `seats`, and at most 2^20 sockets. Returns false with `result` filled; required_* are filled either
// way.
bool admit(const Snapshot& world, const Config& config, const Memory& memory,
           const MatchPolicy& policy, std::span<std::byte> scratch, std::size_t matches,
           std::size_t seats, AssignResult& result);

// 2. Places the arrays in `scratch` (aligned to 8 whatever its address) and says who takes part.
// An agent does if it is seeking or pinned, has command Approach, is in a corridor in `memory`,
// or is Excluded with a socket. NotAvailable first, agent by agent: Excluded without a socket,
// Uncontrolled, or ability.authority 0 (an Excluded agent with a socket is never NotAvailable).
// Then SEAT BY SEAT: the row is settled with the first of
//   Locked      Excluded and naming it (two are Problem::SocketLockedTwice)
//   InCorridor  stage Inside or Leaving of it in `memory`, with command Approach for it still
//   Pinned      docking.pinned and naming it
// and, of several of one kind, the lowest id. The state of the socket does not matter to this.
// Everybody else with one of the two last claims has lost the seat: PinUnusable if pinned (also
// to a socket that is not in the snapshot), else SeatLost, and takes part in the match for the
// other rows. A row with a settled agent takes no part in the match: forbidden throughout,
// price 0.
// A row that is shut (Occupied or Closed) and not settled has a keeper: the lowest id of the
// agents committed to it that have no settled reason.
Roster call_roster(const Snapshot& world, const Memory& memory, std::span<std::byte> scratch);

// 3. The table. Pair (s, a) is allowed if the owner of s is in the snapshot, needs is contained in
// traits, arrival_alone (travel.h) is finite, no PairCost says infinity, and
//   s is open   and a is not the keeper of a shut row, or s is required
//   s is shut   and a is its keeper
// (so a keeper goes to an open required seat or stays; one that may not have its own row is no
// keeper: the entry is emptied and the agent is like any other). Then with all in milliseconds,
// each
//   rounded to the nearest, cost  = arrival_alone + PairCost::seconds + (a is committed to s ? 0
//                                 : keep_price)
//   price = required_price if s is open and required, empty_price + keep_price if open and
//           optional, shut_price if shut with a keeper that may have it, else 0
// (keep_price on both sides adds up to a constant plus keep_price per broken pair, so the sum
// orders matches as assign.h says.)
void fill_table(const Snapshot& world, const Config& config, const Memory& memory,
                const MatchPolicy& policy, Roster& roster);

// 4. After least_cost_match and canonical_match: writes matches and seats, ascending ids, and the
// counts, `feasible` and `status`.
//   agent  settled reason, PinUnusable and SeatLost with the seat it got instead, if any; else
//          Kept, Moved or New by `committed`; unmatched: NotEligible if its
//          column is forbidden throughout, NotWorthIt if an optional open seat it may have is
//          empty, else NoSocketLeft
//   seat   Locked or Matched; an empty one: OwnerMissing, Occupied, Closed, NoEligibleAgent (row
//          forbidden throughout), LeftEmpty if optional, else TooFewAgents
//   missing    required, and neither matched nor locked. A required seat that is Occupied or
//              Closed is missing too, but its keeper, if it stays, stands in Seat::agent
//   in_cause   least_cause() of the lowest missing seat with TooFewAgents; one cause, not all of
//              them
void explain(const Snapshot& world, const Config& config, const MatchPolicy& policy,
             Roster& roster, std::span<Match> matches, std::span<Seat> seats,
             AssignResult& result);

}  // namespace flightweave::detail
