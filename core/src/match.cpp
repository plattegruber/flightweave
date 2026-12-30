// Module "match", release B. Contracts are in match.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "match.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB: nobody is matched.
void least_cost_match(std::span<const std::int32_t>, std::span<const std::int64_t>,
                      std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                      MatchSpace&) {
    for (std::uint32_t& agent : agent_of) agent = no_match;
    for (std::uint32_t& seat : seat_of) seat = no_match;
}

// FLIGHTWEAVE_STUB
void canonical_match(std::span<const std::int32_t>, std::span<const std::int64_t>,
                     std::span<std::uint32_t>, std::span<std::uint32_t>, MatchSpace&) {}

// FLIGHTWEAVE_STUB
std::uint32_t least_cause(std::span<const std::int32_t>, std::uint32_t,
                          std::span<const std::uint32_t>, MatchSpace&) {
    return 0;
}

}  // namespace flightweave::detail
