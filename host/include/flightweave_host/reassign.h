// A host remedy for a berth that cannot be reached: hand the berths on.
//
// The library never assigns berths. A member whose berth lies behind members that already
// hold theirs is led round them (docs/design.md 4.3, "Round taken berths"); where there is
// no way round, because the berth is enclosed on every side, it stops in front of them and
// reports Status::Blocked with host_assist, naming the holder in its way. Only the host can
// help then, and this is the simplest help that works: the blocked agent takes the berth of
// the holder that blocks it, and that holder moves on toward the berth that could not be
// reached. If another holder stands on its straight line there, that one moves on instead
// and the first takes the berth it leaves, and so on: every agent moves at most one berth
// inward, and the last one flies a line that is free.
//
// It works on what a host has: the orders of the last coordination tick and the bodies. It
// is not part of the core, and nothing in the core knows of it.
#pragma once

#include <cstddef>
#include <vector>

#include "flightweave_host/simulator.h"

namespace fwhost {

struct BerthExchangeOptions {
    // s. An agent that was given another berth is left alone this long.
    double quiet_time = 5.0;
    // An agent counts as parked within this distance of its finish, below this speed.
    double parked_distance = 0.5;  // m
    double parked_speed = 0.1;     // m/s
    // m, added to both radii: a parked agent nearer than that to the straight line of an
    // agent that moves on is in its way. The default covers the hold allowance (0.75 m), a
    // required gap of up to 1.5 m, and half a metre to spare.
    double corridor_pad = 2.75;
};

class BerthExchange {
public:
    // The simulator must outlive this object.
    explicit BerthExchange(Simulator& simulator, BerthExchangeOptions options = {});

    // Call after every Simulator::step(). Acts once per coordination tick, on agents that
    // were ordered Blocked with host_assist at that tick behind a parked agent of their own
    // kind (group member or not). Returns how many agents were given another berth.
    std::size_t update();

    std::size_t exchanges() const { return exchanges_; }  // blocked agents helped
    std::size_t moved() const { return moved_; }          // agents given another berth

private:
    Simulator* simulator_ = nullptr;
    BerthExchangeOptions options_;
    std::size_t seen_ = 0;
    std::vector<double> last_change_;
    std::size_t exchanges_ = 0;
    std::size_t moved_ = 0;
};

}  // namespace fwhost
