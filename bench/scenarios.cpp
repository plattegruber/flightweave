#include "scenarios.h"

#include <cmath>
#include <string>

namespace fwbench {

using fwhost::AgentSpec;
using fwhost::Scenario;
using fwhost::Vec3;

namespace {

Scenario base(const char* kind, std::uint32_t agents, double duration) {
    Scenario s;
    s.name = std::string(kind) + "-" + std::to_string(agents);
    s.seed = scene_seed;
    s.physics_hz = 60;
    s.coordination_hz = 20;
    s.max_duration = duration;
    s.min_surface_gap = 1.0;
    s.speed_limit = 14.0;
    s.acceleration_limit = 2.0;
    return s;
}

AgentSpec drone(fwhost::Id id, Vec3 start, Vec3 finish, bool grouped, double deadline) {
    AgentSpec a;
    a.id = id;
    a.grouped = grouped;
    a.controlled = true;
    a.start = start;
    a.finish = finish;
    a.radius = 3.3;
    a.ability.max_speed = 14.0;
    a.ability.max_acceleration = 2.0;
    a.ability.max_braking = 2.0;
    a.deadline = deadline;
    return a;
}

// The centroid of the grouped agents' finishes: the School frame, as the school loader has it.
void set_group(Scenario& s, fwhost::Id group) {
    Vec3 sum{};
    double count = 0;
    for (const AgentSpec& a : s.agents) {
        if (!a.grouped) continue;
        sum = sum + a.finish;
        count += 1.0;
    }
    if (count == 0.0) return;
    s.has_group = true;
    s.group = group;
    s.group_origin = sum * (1.0 / count);
}

}  // namespace

Scenario sparse_scene(std::uint32_t agents) {
    const double duration = 90.0;
    Scenario s = base("sparse", agents, duration);
    const double pitch = 14.0;
    const double travel = 500.0;
    const std::uint32_t per_flight = 6;
    const std::uint32_t flights = (agents + per_flight - 1) / per_flight;
    std::uint32_t columns = 1;
    while (columns * columns < flights) ++columns;
    const std::uint32_t rows = (flights + columns - 1) / columns;
    for (std::uint32_t k = 0; k < agents; ++k) {
        const std::uint32_t flight = k / per_flight;
        const std::uint32_t member = k % per_flight;
        const double fx = (static_cast<double>(flight % columns) - 0.5 * (columns - 1)) * 80.0;
        const double fz = (static_cast<double>(flight / columns) - 0.5 * (rows - 1)) * 60.0;
        const double x = fx + (static_cast<double>(member / 2) - 1.0) * pitch;
        const double z = fz + (static_cast<double>(member % 2) - 0.5) * pitch;
        const Vec3 start{x, -24.0, z};
        s.agents.push_back(drone(1001 + k, start, start + Vec3{0.0, travel, 0.0}, true, duration));
    }
    set_group(s, 1);
    return s;
}

Scenario crowded_scene(std::uint32_t agents, double shift) {
    const double duration = 180.0;
    Scenario s = base("crowded", agents, duration);
    const double pitch = 12.0;
    const double reach = 200.0 + shift;
    const std::uint32_t team_a = (agents + 1) / 2;
    const std::uint32_t team_b = agents - team_a;
    const std::uint32_t columns = agents > 128 ? 4 : 3;

    // One column: `count` agents, rank 0 in front, travelling along `along`, spread along
    // `across`, centred on -reach * along and bound for the mirror image.
    const auto column = [&](std::uint32_t count, fwhost::Id first_id, Vec3 along, Vec3 across,
                            bool grouped) {
        const std::uint32_t per_rank = 2 * columns;
        const std::uint32_t ranks = (count + per_rank - 1) / per_rank;
        for (std::uint32_t k = 0; k < count; ++k) {
            const double layer = static_cast<double>(k % 2) - 0.5;
            const double col = static_cast<double>((k / 2) % columns) - 0.5 * (columns - 1);
            const double rank = 0.5 * (ranks - 1) - static_cast<double>(k / per_rank);
            const Vec3 start = along * (rank * pitch - reach) + across * (col * pitch) +
                               Vec3{0.0, 0.0, layer * pitch};
            s.agents.push_back(
                drone(first_id + k, start, start + along * (2.0 * reach), grouped, duration));
        }
    };
    column(team_a, 1001, Vec3{0.0, 1.0, 0.0}, Vec3{1.0, 0.0, 0.0}, true);
    column(team_b, 2001, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, false);
    set_group(s, 1);

    fwhost::Id id = 1;
    for (const double x : {-30.0, 30.0}) {
        for (const double y : {-30.0, 30.0}) {
            fwhost::ObstacleSpec o;
            o.id = id++;
            o.center = Vec3{x, y, 0.0};
            o.radius = 14.0;
            s.obstacles.push_back(o);
        }
    }
    return s;
}

}  // namespace fwbench
