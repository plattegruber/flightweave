// The smallest complete use of flightweave: two drones fly at each other, each bound for the
// place the other started from. Every coordination tick the host hands the library one
// snapshot and gets one order per drone; between ticks a pilot follows each order with a
// bounded acceleration. Nothing here writes a velocity: the bodies only ever integrate the
// acceleration their pilot chose.
//
// Build: part of the examples (target flightweave_minimal). Exits 0 when both drones hold
// their destinations and the pair never came closer than the required gap.
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <vector>

#include <flightweave/flightweave.h>

namespace fw = flightweave;

int main() {
    const double dt = 0.05;       // s, coordination period (20 Hz)
    const int substeps = 3;       // physics ticks per coordination tick (60 Hz)
    const double h = dt / substeps;
    const double radius = 3.3;    // m

    // --- The world: two ungrouped drones with fixed destinations. Ids are yours to choose.
    fw::Agent agents[2];
    for (int i = 0; i < 2; ++i) {
        const double side = i == 0 ? -1.0 : 1.0;
        agents[i].id = static_cast<fw::Id>(i + 1);
        agents[i].position = {80.0 * side, 0, 0};
        agents[i].velocity = {-8.0 * side, 0, 0};
        agents[i].proxy.radius = radius;
        agents[i].ability = {.max_speed = 14.0, .max_acceleration = 2.0, .max_braking = 2.0};
        agents[i].has_destination = true;
        agents[i].destination = {-80.0 * side, 0, 0};
    }

    // --- What the library needs besides the snapshot. All of it is the host's storage.
    const fw::Config config{};                    // solver policy; the defaults
    auto previous = std::make_unique<fw::Memory>();  // a quarter megabyte: not on the stack
    auto next = std::make_unique<fw::Memory>();
    const fw::Limits limits{.agents = 2};
    std::vector<std::byte> storage(fw::workspace_bytes(limits));
    fw::Workspace workspace;
    if (!workspace.bind(storage, limits)) return 2;
    fw::Guidance orders[2];

    double smallest_gap = fw::infinity;
    for (fw::Tick tick = 0; tick < 1200; ++tick) {
        // 1. One snapshot of everything, sampled at one instant.
        fw::Snapshot world;
        world.clock = {.tick = tick, .dt = dt, .seed = 1};
        world.agents = agents;

        // 2. One coordinated decision.
        const fw::Result result = fw::step(world, config, *previous, *next, workspace, orders);
        if (!result.committed) {
            std::printf("tick %llu rejected: %s\n", static_cast<unsigned long long>(tick),
                        fw::describe(result.problem));
            return 2;
        }
        std::swap(previous, next);

        // Orders come back in ascending id, which is the order of `agents` here. A Hold is
        // only issued to a drone that has arrived.
        if (orders[0].kind == fw::OrderKind::Hold && orders[1].kind == fw::OrderKind::Hold) {
            std::printf("both hold their destinations at t = %.2f s; smallest gap %.3f m "
                        "(required %.3f m)\n",
                        static_cast<double>(tick) * dt, smallest_gap,
                        config.safety.min_surface_gap);
            return smallest_gap >= config.safety.min_surface_gap ? 0 : 1;
        }

        // 3. The pilots: follow the reference motion of each order at the physics rate.
        for (int k = 0; k < substeps; ++k) {
            for (int i = 0; i < 2; ++i) {
                const fw::Guidance& order = orders[i];
                const fw::Reference r = fw::reference(order, dt, (k + 1) * h);
                fw::Vec3 acceleration{};  // Coast and None: no thrust
                if (r.thrust) {
                    fw::Vec3 wanted = r.velocity;
                    if (r.has_position) {  // Hold: close gently on the point to keep
                        wanted = wanted + (r.position - agents[i].position) * 1.0;
                    }
                    acceleration = (wanted - agents[i].velocity) * (1.0 / h);
                    const double size = fw::length(acceleration);
                    if (size > order.acceleration_cap) {
                        acceleration = acceleration * (order.acceleration_cap / size);
                    }
                }
                agents[i].position = agents[i].position + agents[i].velocity * h +
                                     acceleration * (h * h / 2);
                agents[i].velocity = agents[i].velocity + acceleration * h;
            }
            const double gap = fw::length(agents[0].position - agents[1].position) - 2 * radius;
            smallest_gap = std::min(smallest_gap, gap);
        }
    }
    std::printf("not arrived after 60 s\n");
    return 1;
}
