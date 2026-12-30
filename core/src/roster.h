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

// What is known of the owner of each row, for the estimate (travel.h). The three that belong to an
// owner stand in the first of its rows, which `first` names.
struct Reach {
    std::span<std::uint32_t> owner;    // S, index into Snapshot::contacts; npos: not there
    std::span<std::uint32_t> first;    // S, the first row with the same owner
    std::span<double> fixed;           // S, m: proxy radius, or reach of whoever is locked there
    std::span<double> seat;            // S, m: |seat| of the present agent in this row
    std::span<double> farthest;        // S, m: the largest of those at one owner ...
    std::span<std::uint32_t> farthest_row;  // S, ... which row has it ...
    std::span<double> second;          // S, m: ... and the largest without that row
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
    Reach reach;
};

// 1. Refusals, the first of
//   Clock::dt not a number, or not above 0 (nothing else of the clock matters here); Config ranges;
//   MatchPolicy and PairCost ranges (Entity::Config: NotFinite, ConfigOutOfRange); a Memory step()
//   would not read (MemoryVersionMismatch)
//   more than max_agents agents (TooManyAgents) or 2^20 sockets (Entity::Socket, no problem has a
//   name for it): CapacityExceeded
//   ids, two agents locked in one socket, and every entity, as step() checks them (checks.h)
//   `scratch` (WorkspaceTooSmall), `matches` or `seats` (OutputTooSmall) too small:
//   CapacityExceeded
// Returns false with `result` filled; required_* are filled either way. Uses `scratch`, whatever
// its size, to sort ids in; ids that do not fit there and are not ascending cost O(n^2), as in
// validate().
bool admit(const Snapshot& world, const Config& config, const Memory& memory,
           const MatchPolicy& policy, std::span<std::byte> scratch, std::size_t matches,
           std::size_t seats, AssignResult& result);

// 2. Places the arrays in `scratch` (aligned to 8 whatever its address) and says who takes part.
// An agent does if it is seeking or pinned, has command Approach, or is Excluded with a socket.
// (One that is backing out with another command, and does not seek, was cancelled: it is not
// offered a seat.) NotAvailable first, agent by agent: Excluded without a socket, or not guided as
// step() has it: Uncontrolled, ability.authority 0, or a pilot that reports NoControl. (An
// Excluded agent with a socket is never NotAvailable.)
// Then SEAT BY SEAT: the row is settled with the first of
//   Locked      Excluded and naming it (two are Problem::SocketLockedTwice)
//   InCorridor  stage Inside or Leaving of it in `memory`, with command Approach for it still
//   Pinned      docking.pinned and naming it
// and, of several of one kind, the lowest id. The state of the socket does not matter to this.
// Everybody else with one of the two last claims has lost the seat: PinUnusable if pinned, else
// SeatLost, also if the socket is not in the snapshot, and takes part in the match for the
// other rows. (One locked in a socket that is not there is Locked all the same.) A row with a
// settled agent takes no part in the match: forbidden throughout, price 0.
Roster call_roster(const Snapshot& world, const Memory& memory, std::span<std::byte> scratch);

// 3. The table. Pair (s, a) is allowed if the owner of s is in the snapshot, needs is contained in
// traits, arrival_alone (travel.h) is finite, no PairCost says infinity, and
//   s is open   and a is not the keeper of a shut row, or s is required
//   s is shut   and a is its keeper
// A row that is shut (Occupied or Closed) and not settled has a keeper: the lowest id of the
// agents committed to it for whom the rest of this holds. He goes to an open required seat or
// stays. (One committed to it that may not have it, by its traits say, is like any other.) Then
// with all in milliseconds, each rounded to the nearest,
//   cost  = arrival_alone + PairCost::seconds + (a is committed to s ? 0 : keep_price)
//           the first two cut off at max_pair_cost - keep_price, so that the price of breaking a
//           pair is never cut
//   price = required_price if s is open and required, empty_price + keep_price if open and
//           optional, shut_price if shut with a keeper that may have it, else 0
// (keep_price on both sides adds up to a constant plus keep_price per broken pair, so the sum
// orders matches as assign.h says.)
// The full radius of an owner is here the largest of its proxy, the reach of the agent in its
// other sockets, and that of whoever is locked there (dock.h also counts who is on the way in).
void fill_table(const Snapshot& world, const Config& config, const Memory& memory,
                const MatchPolicy& policy, Roster& roster);

// 4. After least_cost_match and canonical_match: writes matches and seats, ascending ids, and the
// counts, `feasible` and `status`.
//   agent  settled reason, PinUnusable and SeatLost with the seat it got instead, if any; else
//          Kept, Moved or New by `committed`; unmatched: NotEligible if its
//          column is forbidden throughout, NotWorthIt if an optional open seat it may have is
//          empty, else NoSocketLeft
//   seat   Locked first; then what is wrong with it, if anything, with the agent that is settled
//          there or keeps it: OwnerMissing, Occupied, Closed; then Matched; an empty one:
//          NoEligibleAgent (row forbidden throughout), LeftEmpty if optional, else TooFewAgents
//   missing    required, and neither Matched nor Locked. A required seat that is Occupied or
//              Closed or has lost its owner is missing too, with its agent in Seat::agent
//   in_cause   least_cause() of the lowest missing seat with TooFewAgents; one cause, not all of
//              them
void explain(const Snapshot& world, const Config& config, const Memory& memory,
             const MatchPolicy& policy, Roster& roster, std::span<Match> matches,
             std::span<Seat> seats, AssignResult& result);

}  // namespace flightweave::detail
