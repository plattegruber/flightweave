// Docking flights made to find what the scenes of docking_scenes.h leave out: engines that
// accelerate and brake unequally, thrust that answers late, bodies that cross the corridor while a
// drone is called back, escorts on slots beside a vessel in use, bystanders, crews that leave past
// one, and a wide crowd that mixes all of it.
//
// What a trial asks for comes from docs/brief/README.md and docs/brief/Acceptance.md, sections B
// and A5, and from what docs/design-b.md claims; it is written beside each one, and none of it from
// what the library happens to do. In short:
//
//   - the checker of docking_check.h finds nothing, also when the orders stop at any tick;
//   - no maneuver is asked for that the body has not got (A5): more brake than another drone has
//     never makes a drone worse off;
//   - whoever can dock docks (B: "progress from free motion to ... ready-to-latch"), and whoever
//     has to wait is told why and by whom ("Identify offending IDs").
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "flightweave_host/docking_scenes.h"

namespace fwhost {

// The name begins with the family: "unequal", "lag", "crossing", "escort", "bystander", "crew".
std::vector<DockingCase> docking_trials();

// --- The wide crowd --------------------------------------------------------------------------

// One or two vessels (balls and boxes, still or turning about any axis), one to six drones of
// unequal strength with a programme each (sent, called back by time or by depth, sent elsewhere,
// undocked and back, or away), and drawn on top of it, each with its own chance: escorts on slots
// beside a vessel, bystanders without a goal, passers-by, bodies that cross at constant velocity,
// latency, thrust lag, measurement noise, a steady push, lost orders. `what` says what was drawn.
// By wide_crowd_quiet every body has passed, no order is lost any more, nobody is called back and
// the bystanders without a goal are sent away: from then on whoever can dock has to.
// scene_crowd() and its seeds are another generator, and stay as they are.
inline constexpr double wide_crowd_quiet = 110;  // s
DockingScene scene_wide_crowd(std::uint64_t seed);

// What came of one flight.
struct CrowdFlight {
    std::uint64_t seed = 0;
    std::string what;
    DockingResult result;
    std::vector<double> took;  // s, one per docking: from the order to dock until it was latched
    int sent = 0;              // drones that are to be in a socket at the end
    // Of those, who is not: turned down for good, with a reason that says it cannot dock there
    // (SpinTooFast, CannotDock, NoWayOut, StagingTooClose) ..
    int refused = 0;
    int never_docked = 0;      // .. and the others,
    std::string stranded;      // "id: phase, reason", empty if there are none
    bool clean() const { return !result.refused && result.check.clean(); }
    // Worth a line: a rule broken, a conflict, a drone that never arrived.
    bool bad() const { return !clean() || result.conflicts() > 0 || !stranded.empty(); }
    std::string line() const;
};
CrowdFlight fly_wide_crowd(std::uint64_t seed);

struct CrowdTally {
    int flights = 0;
    int broken = 0;       // flights with a violation, or with every tick rejected
    int in_conflict = 0;  // flights
    int with_stranded = 0;  // flights
    int sent = 0;
    int refused = 0;
    int stranded = 0;
    std::uint64_t conflict_ticks = 0;
    std::array<std::uint64_t, docking_rule_count> violations{};  // steps, by rule
    std::array<int, docking_rule_count> flights_by_rule{};
    double least_agent_gap = flightweave::infinity;   // m
    double least_vessel_gap = flightweave::infinity;
    double least_hull_gap = flightweave::infinity;
    std::vector<double> took;  // s
    void add(const CrowdFlight& flight);
    // The value below which `share` of the dockings were done, s; -1 if there were none.
    double time_to_dock(double share) const;
    std::string summary() const;
};

}  // namespace fwhost
