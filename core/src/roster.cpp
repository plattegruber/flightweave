// Module "roster", release B. Contracts are in roster.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "roster.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
bool admit(const Snapshot&, const Config&, const Memory&, const MatchPolicy&, std::span<std::byte>,
           std::size_t, std::size_t, AssignResult& result) {
    result.status = AssignStatus::NotImplemented;
    return false;
}

// FLIGHTWEAVE_STUB
Roster call_roster(const Snapshot&, const Memory&, std::span<std::byte>) { return {}; }

// FLIGHTWEAVE_STUB
void fill_table(const Snapshot&, const Config&, const Memory&, const MatchPolicy&, Roster&) {}

// FLIGHTWEAVE_STUB
void explain(const Snapshot&, const Config&, const MatchPolicy&, Roster&, std::span<Match>,
             std::span<Seat>, AssignResult&) {}

}  // namespace flightweave::detail
