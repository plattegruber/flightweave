// A Stop order brakes at the rate its checked path brakes at.
//
// The brake candidate asked for the contingency brake (contingency_brake_fraction of
// max_braking) and was then shortened like any other candidate to acceleration_fraction of
// what the body has. Both fractions are valid anywhere in (0, 1]. With acceleration_fraction
// below contingency_brake_fraction the path that was swept and remembered braked at the
// shortened rate for the commit period, while the Stop order it became tells the pilot to
// brake at fallback_brake from second 0. Order and checked path were then two motions:
// after every Stop order the body was 8.75e-4 m (0.5 * (1.7 - 1.0) * 0.05^2) off the
// position the library had planned, against 4e-15 m with the default fractions.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>

#include "flight_mini.h"
#include "flightweave/flightweave.h"

using namespace flightweave;

namespace {

struct Errors {
    int stops = 0;           // Stop orders issued
    double after_stop = 0;   // m, largest tracking error the library saw a tick after one
    double after_other = 0;  // m, after a Velocity or Coast order
};

// One drone at 11 m/s towards a wall it cannot pass: it is stopped in front of it.
Errors fly(double acceleration_fraction, double contingency_brake_fraction) {
    mini::World w;
    w.agents.push_back(mini::drone(1, {0, 0, 0}, {0, 400, 0}));
    w.agents[0].velocity = {0, 11, 0};
    Contact wall;
    wall.id = 50;
    wall.kind = ContactKind::Obstacle;
    wall.position = {0, 200, 0};
    wall.proxy.radius = 150;
    w.contacts.push_back(wall);
    w.config.safety.acceleration_fraction = acceleration_fraction;
    w.config.safety.contingency_brake_fraction = contingency_brake_fraction;
    w.start();
    Errors e;
    OrderKind last = OrderKind::None;
    std::size_t seen = 0;
    while (w.time() < 30.0) {
        w.step();
        if (w.orders.size() == seen) {
            continue;
        }
        // A coordination tick has just run: Memory holds the error of the order before it.
        const double error = w.memory().agents[0].tracking_error;
        if (last == OrderKind::Stop) {
            e.after_stop = std::max(e.after_stop, error);
        } else if (last == OrderKind::Velocity || last == OrderKind::Coast) {
            e.after_other = std::max(e.after_other, error);
        }
        seen = w.orders.size();
        last = w.orders.back()[0].kind;
        e.stops += last == OrderKind::Stop;
    }
    REQUIRE(w.rejected == 0);
    return e;
}

}  // namespace

TEST_CASE("stop order: the pilot and the checked path brake at the same rate",
          "[orders][candidates][flight]") {
    struct Fractions {
        double acceleration, brake;
    };
    for (const Fractions f : {Fractions{0.9, 0.85}, Fractions{0.5, 0.85}, Fractions{0.3, 1.0},
                              Fractions{1.0, 0.7}}) {
        const Errors e = fly(f.acceleration, f.brake);
        INFO("acceleration_fraction " << f.acceleration << ", contingency_brake_fraction "
                                      << f.brake << ": " << e.stops << " Stop orders, error "
                                      << e.after_stop << " m after them, " << e.after_other
                                      << " m after the others");
        CHECK(e.stops >= 20);
        CHECK(e.after_stop < 1e-9);
        CHECK(e.after_other < 1e-9);
    }
}
