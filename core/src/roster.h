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
    // Locked, InCorridor, Pinned, PinUnusable or NotAvailable: settled before the match, and
    // then its column is forbidden throughout. New otherwise.
    MatchReason settled = MatchReason::New;
};

struct Roster {
    std::span<Entrant> agents;           // A
    std::span<std::uint32_t> sockets;       // S, indices into Snapshot::sockets by ascending id
    std::span<std::uint32_t> settled_agent; // S, column settled into this row, or no_match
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
// or is Excluded with a socket. Settled, the first that applies:
//   Locked        Excluded, and its socket is in the snapshot
//   NotAvailable  Excluded without one, Uncontrolled, or ability.authority 0
//   InCorridor    stage Inside in `memory` with command Approach for that socket, which is in the
//                 snapshot
//   Pinned        docking.pinned and its socket is there, with nobody else locked in it;
//   PinUnusable   pinned otherwise. Of two pinned to one socket the lower id has it.
// A row with a settled agent takes no part in the match: forbidden throughout, price 0.
Roster call_roster(const Snapshot& world, const Memory& memory, std::span<std::byte> scratch);

// 3. The table. Pair (s, a) is allowed if s is Open, its owner is in the snapshot, needs is
// contained in traits, both turn abilities are > 0, and no PairCost says infinity; and, if s is
// Occupied or Closed, for the agent committed to it alone. Then with all in milliseconds, each
//   rounded to the nearest, cost  = arrival_alone + PairCost::seconds + (a is committed to s ? 0
//                                 : keep_price)
//   price = empty_price + keep_price if s is optional or not Open, required_price if required
// (keep_price on both sides adds up to a constant plus keep_price per broken pair, so the sum
// orders matches as assign.h says.)
void fill_table(const Snapshot& world, const Config& config, const Memory& memory,
                const MatchPolicy& policy, Roster& roster);

// 4. After least_cost_match and canonical_match: writes matches and seats, ascending ids, and the
// counts, `feasible` and `status`.
//   agent  settled reason; else Kept, Moved or New by `committed`; unmatched: NotEligible if its
//          column is forbidden throughout, NotWorthIt if an optional open seat it may have is
//          empty, else NoSocketLeft
//   seat   Locked or Matched; an empty one: OwnerMissing, Occupied, Closed, NoEligibleAgent (row
//          forbidden throughout), LeftEmpty if optional, else TooFewAgents
//   missing    required, and neither matched nor locked. A required seat that is Occupied or
//              Closed is missing too, but the agent committed to it still stands in Seat::agent
//   in_cause   least_cause() of the lowest missing seat with TooFewAgents; one cause, not all of
//              them
void explain(const Snapshot& world, const Config& config, const MatchPolicy& policy,
             Roster& roster, std::span<Match> matches, std::span<Seat> seats,
             AssignResult& result);

}  // namespace flightweave::detail
