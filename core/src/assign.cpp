// Module "assign": the entry point of the match, release B. The contract is in assign.h.
//
// When it is written it is six calls: admit, call_roster, fill_table (roster.h), least_cost_match,
// canonical_match (match.h), explain (roster.h).
#include "flightweave/assign.h"

#include <cstdint>

namespace flightweave {
namespace {

std::uint32_t capped(std::size_t count) {
    return count < 0xffffffffu ? static_cast<std::uint32_t>(count) : 0xffffffffu;
}

}  // namespace

// FLIGHTWEAVE_STUB. Writes no match and no seat, and says so. What the call will need is already
// true: every agent of the snapshot is counted, which is never too few.
AssignResult assign(const Snapshot& world, const Config&, const Memory&, const MatchPolicy&,
                    std::span<std::byte>, std::span<Match>, std::span<Seat>) {
    AssignResult result;
    result.status = AssignStatus::NotImplemented;
    result.problem = Problem::NotImplemented;
    result.required_matches = capped(world.agents.size());
    result.required_seats = capped(world.sockets.size());
    result.required_scratch_bytes = assign_bytes(result.required_matches, result.required_seats);
    return result;
}

}  // namespace flightweave
