// Module "assign": the entry point of the match, release B. The contract is in assign.h.
#include "flightweave/assign.h"

#include "match.h"
#include "roster.h"

namespace flightweave {

AssignResult assign(const Snapshot& world, const Config& config, const Memory& memory,
                    const MatchPolicy& policy, std::span<std::byte> scratch,
                    std::span<Match> matches, std::span<Seat> seats) {
    AssignResult result;
    if (!detail::admit(world, config, memory, policy, scratch, matches.size(), seats.size(),
                       result)) {
        return result;
    }
    detail::Roster roster = detail::call_roster(world, memory, scratch);
    detail::fill_table(world, config, memory, policy, roster);
    detail::least_cost_match(roster.cost, roster.price, roster.agent_of, roster.seat_of,
                             roster.space);
    detail::canonical_match(roster.cost, roster.price, roster.agent_of, roster.seat_of,
                            roster.space);
    detail::explain(world, config, memory, policy, roster, matches, seats, result);
    return result;
}

}  // namespace flightweave
