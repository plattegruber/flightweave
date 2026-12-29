// Safety::tracking_tolerance = 0, the lower end of its range.
//
// The derate test compares the realised position with the planned one against half the
// tracking tolerance. At a tolerance of 0 the threshold was 0, and the rounding difference
// of a pilot that tracks exactly (some 1e-15 m) was above it on almost every tick: 1180 of
// 1200 orders were LimitedAuthority at the authority floor and the agent was 117 m short of
// its destination after 60 s, with a pilot that never saturated.
#include <catch2/catch_test_macros.hpp>

#include "flight_mini.h"
#include "flightweave/flightweave.h"

using namespace flightweave;

TEST_CASE("a tracking tolerance of zero does not derate a pilot that tracks exactly",
          "[flight][authority]") {
    mini::World w;
    w.agents.push_back(mini::drone(1, {0, 0, 0}, {300, 40, -20}));
    w.config.safety.tracking_tolerance = 0.0;
    w.start();
    REQUIRE(w.bound());
    w.run_until(60);

    REQUIRE(w.rejected == 0);
    INFO("pilot tracking error " << w.tracking_error[0] << " m, lowest scale "
                                 << w.lowest_scale[0]);
    CHECK(w.saturated_ticks[0] == 0);
    CHECK(w.count_status(Status::LimitedAuthority) == 0);
    CHECK(w.lowest_scale[0] == 1.0);
    CHECK(length(w.frames.back()[0].position - Vec3{300, 40, -20}) < 0.5);
}
