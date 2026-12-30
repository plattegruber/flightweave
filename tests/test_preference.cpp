// Module "preference": arrival curve and leg cap, route and corridor, flock terms, the
// obstacle detour with its latched plane, and their composition into the preferred velocity.
//
// Only this module is exercised. The World is assembled by hand (the resolve module is not
// relied on) and motion is integrated by a small point mass below, standing in for the
// selection and the pilot: it closes the velocity error the way candidate::preferred does and
// clamps the result to the planning acceleration.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

#include "arrival.h"
#include "detour.h"
#include "flock.h"
#include "preferred.h"
#include "route.h"

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double tick_dt = 0.05;

// A hand-built tick: the views a real step would have resolved.
struct Scene {
    Config config{};
    std::deque<Agent> agent_inputs;      // deques: element addresses stay put
    std::deque<Contact> contact_inputs;
    std::deque<Group> group_inputs;
    std::vector<Waypoint> waypoints;
    std::vector<AgentView> agents;
    std::vector<ContactView> contacts;
    std::vector<GroupView> groups;
    std::vector<AgentMemory> memory;
    Snapshot snapshot{};
    World world{};

    std::uint32_t add_group(Id id, Vec3 origin, const Style& style,
                            GroupMode mode = GroupMode::School) {
        Group g;
        g.id = id;
        g.mode = mode;
        g.frame.position = origin;
        g.style = style;
        group_inputs.push_back(g);
        GroupView view;
        view.in = &group_inputs.back();
        view.target_status = Status::Valid;
        view.position = origin;
        groups.push_back(view);
        return static_cast<std::uint32_t>(groups.size() - 1);
    }

    // The school drone of fixtures/school.json at full authority. Agents must be added in
    // ascending id.
    std::uint32_t add_agent(Id id, Vec3 position, Vec3 goal, std::uint32_t group = npos) {
        Agent a;
        a.id = id;
        a.position = position;
        a.proxy.radius = 3.3;
        a.ability.max_speed = 14.0;
        a.ability.max_acceleration = 2.0;
        a.ability.max_braking = 2.0;
        if (group == npos) {
            a.has_destination = true;
            a.destination = goal;
        } else {
            a.group = group_inputs[group].id;
            a.has_slot = true;
            a.slot = goal - groups[group].position;
        }
        agent_inputs.push_back(a);
        AgentView view;
        view.in = &agent_inputs.back();
        view.group = group;
        view.guided = true;
        view.body = true;
        view.position = position;
        view.point = position;
        view.radius = 3.3;
        view.planning.speed_cap = 13.3;
        view.planning.acceleration = 1.8;
        view.planning.contingency_brake = 1.7;
        view.planning.arrival_brake = 1.2;
        view.target.status = Status::Valid;
        view.target.has_goal = true;
        view.target.position = goal;
        if (group != npos) {
            view.target.offset = goal - groups[group].position;
            view.target.velocity = groups[group].velocity;
            view.target.rest_velocity = groups[group].velocity;
            view.rest_velocity = groups[group].velocity;
        }
        view.spacing = 12.0;
        agents.push_back(view);
        AgentMemory m;
        m.id = id;
        memory.push_back(m);
        return static_cast<std::uint32_t>(agents.size() - 1);
    }

    std::uint32_t add_obstacle(Id id, Vec3 position, double radius, Vec3 velocity = {}) {
        Contact c;
        c.id = id;
        c.kind = ContactKind::Obstacle;
        c.position = position;
        c.velocity = velocity;
        c.proxy.radius = radius;
        contact_inputs.push_back(c);
        ContactView view;
        view.in = &contact_inputs.back();
        view.position = position;
        view.velocity = velocity;
        view.radius = radius;
        view.obstacle = true;
        contacts.push_back(view);
        return static_cast<std::uint32_t>(contacts.size() - 1);
    }

    // Group statistics and the spans; call after building and after moving anything.
    void link() {
        for (std::uint32_t g = 0; g < groups.size(); ++g) {
            GroupView& group = groups[g];
            group.members = 0;
            Vec3 position{}, velocity{};
            for (const AgentView& a : agents) {
                if (a.group == g && a.body) {
                    ++group.members;
                    position = position + a.position;
                    velocity = velocity + a.velocity;
                }
            }
            if (group.members > 0) {
                group.centroid = position * (1.0 / group.members);
                group.mean_velocity = velocity * (1.0 / group.members);
            }
        }
        snapshot.clock.dt = tick_dt;
        snapshot.waypoints = waypoints;
        world.snapshot = &snapshot;
        world.config = &config;
        world.dt = tick_dt;
        world.seed = 47031;
        world.agents = agents;
        world.contacts = contacts;
        world.groups = groups;
        world.memory = memory;
    }

    Preference prefer(std::uint32_t agent) { return preferred_velocity(world, agent, memory[agent]); }

    // One coordination period of a point mass that follows the preference: the acceleration
    // candidate::preferred asks for, shortened to the planning acceleration.
    Vec3 fly(std::uint32_t agent, const Preference& preference) {
        AgentView& a = agents[agent];
        Vec3 acceleration{};
        if (!memory[agent].coasting) {
            acceleration = preference.feedforward +
                           (preference.velocity - a.velocity) * (1.0 / preference.response_time);
        }
        const double size = length(acceleration);
        if (size > a.planning.acceleration) {
            acceleration = acceleration * (a.planning.acceleration / size);
        }
        a.position = a.position + a.velocity * tick_dt + acceleration * (0.5 * tick_dt * tick_dt);
        a.velocity = a.velocity + acceleration * tick_dt;
        a.point = a.position;
        a.point_velocity = a.velocity;
        ++world.tick;
        return acceleration;
    }
};

double distance_to_line(Vec3 from, Vec3 direction, Vec3 center) {
    const Vec3 rel = center - from;
    return length(rel - direction * dot(rel, direction));
}

Style plain_style() {
    Style s = Style::loose();
    s.variation = 0.0;  // every member identical: the geometry below is then exact
    return s;
}

// The thirty school drones on their 3 x 5 x 2 grid, 500 m from their berths, and the obstacle.
constexpr Vec3 school_obstacle{0.0, 250.0, 0.0};
void build_school(Scene& scene, const Style& style) {
    const std::uint32_t group = scene.add_group(1, {0.0, 476.0, 0.0}, style);
    Id id = 101;
    for (int row = 0; row < 5; ++row) {
        for (int lane = -1; lane <= 1; ++lane) {
            for (int deck = -1; deck <= 1; deck += 2) {
                const Vec3 start{12.0 * lane, -24.0 + 12.0 * row, 6.0 * deck};
                scene.add_agent(id++, start, start + Vec3{0.0, 500.0, 0.0}, group);
            }
        }
    }
    scene.add_obstacle(1, school_obstacle, 42.0);
    scene.link();
}

}  // namespace

// --- Arrival ---------------------------------------------------------------------------

TEST_CASE("arrival curve: shape, limits and the figures of the design record", "[preference][arrival]") {
    const double b = 1.2, T = 1.25;
    CHECK(arrival_speed(0.0, b, T) == 0.0);
    CHECK(arrival_speed(-1.0, b, T) == 0.0);
    CHECK_THAT(arrival_speed(0.5, b, T), WithinAbs(0.357, 0.002));
    CHECK_THAT(arrival_speed(0.13, b, T), WithinAbs(0.1, 0.002));
    CHECK_THAT(arrival_speed(90.0, b, T), WithinAbs(13.3, 0.05));  // where the curve takes over
    // Near the slot it is an exponential settle, d / T, to full precision.
    CHECK_THAT(arrival_speed(1e-9, b, T), WithinRel(1e-9 / T, 1e-6));
    // Far out it is the constant-deceleration curve less the lag b T.
    CHECK_THAT(arrival_speed(1e6, b, T), WithinRel(std::sqrt(2.0 * b * 1e6) - b * T, 1e-6));
    // With no settle time it is the plain brake curve.
    CHECK_THAT(arrival_speed(50.0, b, 0.0), WithinRel(std::sqrt(2.0 * b * 50.0), 1e-12));

    double last = 0.0;
    for (double d = 1e-3; d < 2000.0; d *= 1.3) {
        const double s = arrival_speed(d, b, T);
        CHECK(s > last);  // monotonic
        last = s;
        const double decel = arrival_deceleration(s, b, T);
        CHECK(decel > 0.0);
        CHECK(decel < b);  // the implied deceleration is below the arrival brake everywhere
        // ... and is the exact derivative of the curve: s ds/dd.
        const double h = 1e-4 * d;
        const double slope = (arrival_speed(d + h, b, T) - arrival_speed(d - h, b, T)) / (2.0 * h);
        CHECK_THAT(decel, WithinRel(s * slope, 1e-5));
    }
    CHECK(arrival_deceleration(0.0, b, T) == 0.0);
}

TEST_CASE("leg cap, berth fade and hold conditions", "[preference][arrival]") {
    // Design record 4.3: 15.5 m/s for a full-authority agent on a 500 m leg, 7.75 m/s at
    // 0.5 m/s^2 of braking (arrival brakes 1.2 and 0.3 m/s^2).
    CHECK_THAT(leg_speed_cap(500.0, 1.2, 0.2), WithinAbs(15.49, 0.01));
    CHECK_THAT(leg_speed_cap(500.0, 0.3, 0.2), WithinAbs(7.746, 0.001));
    CHECK(leg_speed_cap(0.0, 1.2, 0.2) == 0.0);

    CHECK(berth_fade(10.0, 15.0, 60.0) == 0.0);
    CHECK(berth_fade(15.0, 15.0, 60.0) == 0.0);
    CHECK(berth_fade(60.0, 15.0, 60.0) == 1.0);
    CHECK(berth_fade(1e4, 15.0, 60.0) == 1.0);
    CHECK_THAT(berth_fade(37.5, 15.0, 60.0), WithinAbs(0.5, 1e-12));
    CHECK(berth_fade(20.0, 15.0, 60.0) < berth_fade(30.0, 15.0, 60.0));
    CHECK(berth_fade(4.9, 5.0, 5.0) == 0.0);  // inner == outer: a step
    CHECK(berth_fade(5.1, 5.0, 5.0) == 1.0);

    Scene scene;
    const std::uint32_t a = scene.add_agent(1, {0.0, 0.0, 0.0}, {0.3, 0.0, 0.0});
    scene.link();
    const ArrivalPolicy policy{};
    CHECK(hold_allowance(policy, scene.config) == 0.75);
    CHECK(inside_arrival(scene.agents[a], policy));
    CHECK_FALSE(hold_lost(scene.agents[a], policy, scene.config));
    scene.agents[a].point_velocity = {0.2, 0.0, 0.0};  // too fast
    CHECK_FALSE(inside_arrival(scene.agents[a], policy));
    scene.agents[a].point_velocity = {};
    scene.agents[a].point = {-0.3, 0.0, 0.0};  // 0.6 m out: not arrived, hold not lost
    CHECK_FALSE(inside_arrival(scene.agents[a], policy));
    CHECK_FALSE(hold_lost(scene.agents[a], policy, scene.config));
    scene.agents[a].point = {-0.5, 0.0, 0.0};  // 0.8 m out
    CHECK(hold_lost(scene.agents[a], policy, scene.config));
    scene.agents[a].point = {0.3, 0.0, 0.0};
    scene.agents[a].target.status = Status::StaleTarget;  // no station without a target
    CHECK_FALSE(inside_arrival(scene.agents[a], policy));
    CHECK(hold_lost(scene.agents[a], policy, scene.config));
}

namespace {

struct Flight {
    double time = 0.0;           // s until inside the arrival tolerances
    double peak_speed = 0.0;
    double peak_braking = 0.0;   // m/s^2, along the track
    double overshoot = 0.0;      // m past the slot along the track, at worst
    bool arrived = false;
    bool wants_hold = false;
};

// Flies one ungrouped agent along a straight leg with the point mass.
Flight fly_leg(double leg, double acceleration, double arrival_brake, Vec3 direction) {
    Scene scene;
    const Vec3 goal = direction * leg;
    const std::uint32_t a = scene.add_agent(7, {}, goal);
    scene.agents[a].planning.acceleration = acceleration;
    scene.agents[a].planning.arrival_brake = arrival_brake;
    scene.link();
    const ArrivalPolicy policy{};
    Flight flight;
    for (int tick = 0; tick < 20 * 400; ++tick) {
        const Preference p = scene.prefer(a);
        const AgentView& view = scene.agents[a];
        const double along = dot(view.position, direction);
        if (along - leg > flight.overshoot) {
            flight.overshoot = along - leg;
        }
        if (length(view.velocity) > flight.peak_speed) {
            flight.peak_speed = length(view.velocity);
        }
        if (inside_arrival(view, policy)) {
            flight.arrived = true;
            flight.wants_hold = p.wants_hold;
            flight.time = tick * tick_dt;
            break;
        }
        const Vec3 acc = scene.fly(a, p);
        if (-dot(acc, direction) > flight.peak_braking) {
            flight.peak_braking = -dot(acc, direction);
        }
    }
    return flight;
}

}  // namespace

TEST_CASE("a point mass following the arrival curve arrives without overshoot", "[preference][arrival]") {
    const Vec3 oblique = normalized(Vec3{0.3, 0.9, -0.4});  // no axis is special
    SECTION("full authority, 500 m") {
        for (const Vec3 direction : {Vec3{0.0, 1.0, 0.0}, oblique}) {
            const Flight f = fly_leg(500.0, 1.8, 1.2, direction);
            REQUIRE(f.arrived);
            CHECK(f.wants_hold);
            CHECK(f.overshoot <= 0.0);
            CHECK(f.peak_speed <= 13.3 + 1e-9);
            CHECK(f.peak_speed > 13.2);
            CHECK(f.peak_braking <= 1.2 + 1e-9);  // never more than the arrival brake
            // Design record section 9: 7.4 s + 27.7 s + 17.1 s, about 52 s before the hold.
            CHECK(f.time > 45.0);
            CHECK(f.time < 58.0);
        }
    }
    SECTION("weak agent, 0.45 m/s^2: slower by the leg cap, still no overshoot") {
        const Flight f = fly_leg(500.0, 0.45, 0.3, oblique);
        REQUIRE(f.arrived);
        CHECK(f.overshoot <= 0.0);
        CHECK(f.peak_speed <= 7.75);
        CHECK(f.peak_speed > 7.6);
        CHECK(f.peak_braking <= 0.3 + 1e-9);
        CHECK(f.time < 150.0);
    }
    SECTION("short legs") {
        for (const double leg : {0.8, 3.0, 20.0, 95.0}) {
            const Flight f = fly_leg(leg, 1.8, 1.2, oblique);
            REQUIRE(f.arrived);
            CHECK(f.overshoot <= 0.0);
            CHECK(f.peak_braking <= 1.2 + 1e-9);
        }
    }
}

// --- Detour geometry -------------------------------------------------------------------

TEST_CASE("segment_blocked and tangent_direction", "[preference][detour]") {
    const Vec3 center{0.0, 100.0, 0.0};
    CHECK(segment_blocked({0, 0, 0}, {0, 200, 0}, center, 10.0));
    CHECK(segment_blocked({9.9, 0, 0}, {9.9, 200, 0}, center, 10.0));
    CHECK_FALSE(segment_blocked({10.1, 0, 0}, {10.1, 200, 0}, center, 10.0));
    CHECK_FALSE(segment_blocked({0, 0, 0}, {0, 80, 0}, center, 10.0));    // stops short
    CHECK_FALSE(segment_blocked({0, 120, 0}, {0, 300, 0}, center, 10.0));  // already past
    CHECK(segment_blocked({0, 95, 0}, {0, 95, 0}, center, 10.0));          // a point inside
    CHECK_FALSE(segment_blocked({0, 0, 0}, {0, 0, 0}, center, 10.0));

    // Arbitrary 3D geometry: the tangent is a unit vector in the detour plane, on the cone,
    // leaning toward the chosen side.
    const Vec3 c{30.0, 120.0, -45.0};
    const Vec3 side = normalized(cross(c, Vec3{0.2, -0.1, 0.9}));
    const Vec3 normal = normalized(cross(c, side));
    const double radius = 50.0;
    const Vec3 t = tangent_direction(c, radius, normal);
    CHECK_THAT(length(t), WithinAbs(1.0, 1e-12));
    CHECK_THAT(dot(t, normal), WithinAbs(0.0, 1e-12));
    CHECK(dot(t, side) > 0.0);
    CHECK_THAT(distance_to_line({}, t, c), WithinAbs(radius, 1e-9));  // grazes the sphere
    // The opposite normal is the mirror image: the other way round.
    const Vec3 mirror = tangent_direction(c, radius, -normal);
    CHECK(dot(mirror, side) < 0.0);
    CHECK_THAT(dot(mirror, normalized(c)), WithinAbs(dot(t, normalized(c)), 1e-12));
    // Inside: along the surface and outward.
    const Vec3 inside = tangent_direction(c * 0.2, radius, normal);
    CHECK_THAT(length(inside), WithinAbs(1.0, 1e-12));
    CHECK(dot(inside, c) < 0.0);
    CHECK(dot(inside, side) > 0.0);
}

TEST_CASE("school.json: every lane is turned onto its tangent, on its own side", "[preference][detour]") {
    Scene scene;
    build_school(scene, plain_style());
    REQUIRE(scene.agents.size() == 30);
    const double rho = 42.0 + 3.3 + 1.0 + 0.25 + 3.0;  // 49.55 m, design record section 9

    for (std::uint32_t k = 0; k < scene.agents.size(); ++k) {
        INFO("agent " << scene.agent_inputs[k].id);
        AgentView& a = scene.agents[k];
        if (a.position.y == -24.0) {
            // The back row starts 274 m from the obstacle, outside the 20 s * 13.3 m/s = 266 m
            // look-ahead: straight down the lane at first, deflected "after about 8 m".
            const Preference early = scene.prefer(k);
            CHECK(early.phase == Phase::Transit);
            CHECK(scene.memory[k].detour_obstacle == no_id);
            CHECK(early.goal_velocity == Vec3{0.0, 13.3, 0.0});
            CHECK(early.velocity.y > 13.0);
            a.position.y = a.point.y = -15.0;
        }
        const Preference p = scene.prefer(k);
        CHECK(p.phase == Phase::Detour);
        CHECK(p.reason == Reason::Detour);
        CHECK_FALSE(p.route_blocked);
        CHECK_FALSE(p.goal_inside_keep_out);
        CHECK(scene.memory[k].detour_obstacle == 1);

        // The detour turns; it never changes speed. What it turned was the goal velocity (at
        // cruise) plus the flock terms, capped at cruise. (The back row was moved to 3 m
        // behind the next one above, so separation holds it back by most of a metre a second.)
        CHECK_THAT(p.cruise, WithinAbs(13.3, 1e-12));
        CHECK(length(p.velocity) <= p.cruise * (1.0 + 1e-12));
        CHECK(length(p.velocity) > 0.93 * p.cruise);

        // On the tangent cone of the detour sphere: the line flown grazes it.
        const Vec3 heading = normalized(p.velocity);
        const Vec3 c = school_obstacle - a.point;
        CHECK_THAT(distance_to_line(a.point, heading, school_obstacle), WithinAbs(rho, 1e-7));
        CHECK(dot(heading, c) > 0.0);
        // 7.6 to 11.1 degrees off +Y in the design record; no turn is needed going in.
        CHECK(heading.y < 0.9925);  // more than 7 degrees
        CHECK(heading.y > 0.9781);  // less than 12 degrees

        // The latched plane: unit normal through the line to the centre.
        const Vec3 m = scene.memory[k].detour_normal;
        CHECK_THAT(length(m), WithinAbs(1.0, 1e-12));
        CHECK_THAT(dot(m, normalized(c)), WithinAbs(0.0, 1e-12));
        CHECK_THAT(dot(m, heading), WithinAbs(0.0, 1e-12));

        // Each agent goes round on the side its own lane lies on: six files.
        const Vec3 lane = a.position;
        if (lane.x == 0.0) {
            CHECK(heading.x == 0.0);
        } else {
            CHECK(heading.x * lane.x > 0.0);
        }
        CHECK(heading.z * lane.z > 0.0);
        // Azimuth of the side about the travel axis: that of the lane (+-90, +-26.6, ...).
        CHECK_THAT(heading.x * lane.z - heading.z * lane.x, WithinAbs(0.0, 2e-3));

        // The goal part, before the detour, was straight down the lane.
        CHECK_THAT(p.goal_velocity.y, WithinAbs(13.3, 1e-9));
    }

    SECTION("the result does not depend on the tick or on being asked twice") {
        std::vector<Preference> first;
        for (std::uint32_t k = 0; k < scene.agents.size(); ++k) {
            first.push_back(scene.prefer(k));
        }
        const std::vector<AgentMemory> saved = scene.memory;
        scene.world.tick = 977;
        for (std::uint32_t k = 0; k < scene.agents.size(); ++k) {
            const Preference again = scene.prefer(k);
            CHECK(again.velocity == first[k].velocity);
            CHECK(again.feedforward == first[k].feedforward);
            CHECK(scene.memory[k] == saved[k]);
        }
    }
}

TEST_CASE("the detour plane is latched for the whole pass", "[preference][detour]") {
    // One corner-lane drone flown all the way round by the point mass.
    Scene scene;
    const Vec3 start{12.0, -24.0, 6.0};
    const std::uint32_t a = scene.add_agent(105, start, start + Vec3{0.0, 500.0, 0.0});
    scene.add_obstacle(1, school_obstacle, 42.0);
    scene.link();
    const double rho = 49.55;

    int latched_ticks = 0, latch_starts = 0;
    bool was_latched = false, arrived = false;
    Vec3 normal{};
    Vec3 last_heading{};
    double closest = infinity, sharpest = 1.0, smoothest_after_entry = 1.0;
    int latched_for = 0;
    for (int tick = 0; tick < 20 * 120 && !arrived; ++tick) {
        const Preference p = scene.prefer(a);
        const AgentMemory& m = scene.memory[a];
        const AgentView& view = scene.agents[a];
        const bool latched = m.detour_obstacle == 1;
        if (latched) {
            ++latched_ticks;
            CHECK(p.phase == Phase::Detour);
            if (!was_latched) {
                ++latch_starts;
                normal = m.detour_normal;
            }
            // Bit for bit the same plane on every tick of the pass.
            CHECK(m.detour_normal == normal);
        } else {
            CHECK(m.detour_normal == Vec3{});
            CHECK(p.phase != Phase::Detour);
        }
        was_latched = latched;

        // Speed is never changed by the detour, and the request never points into the
        // detour sphere: the line it flies along stays outside it.
        CHECK(length(p.velocity) <= p.cruise * (1.0 + 1e-12));
        if (length(p.velocity) > 1.0) {
            const Vec3 heading = normalized(p.velocity);
            const Vec3 c = school_obstacle - view.point;
            if (latched && dot(heading, c) > 0.0 && length(c) > rho) {
                CHECK(distance_to_line(view.point, heading, school_obstacle) > rho - 1e-6);
            }
            latched_for = latched ? latched_for + 1 : 0;
            if (!(last_heading == Vec3{})) {
                sharpest = std::min(sharpest, dot(heading, last_heading));
                if (latched_for != 1) {
                    smoothest_after_entry = std::min(smoothest_after_entry, dot(heading, last_heading));
                }
            }
            last_heading = heading;
        }
        // It stays on its own side all the way: never crosses to -x or -z.
        CHECK(view.position.x > 0.0);
        CHECK(view.position.z > 0.0);
        closest = std::min(closest, length(school_obstacle - view.position));
        arrived = inside_arrival(view, ArrivalPolicy{});
        scene.fly(a, p);
    }
    CHECK(arrived);
    CHECK(latch_starts == 1);     // latched once, released once, never re-latched
    CHECK(latched_ticks > 200);   // more than 10 s of the flight
    CHECK_FALSE(was_latched);
    // Required centre distance is 46.55 m; the detour keeps its 3 m margin on top.
    CHECK(closest > rho - 0.5);
    // The one step in the preferred heading is where the obstacle enters the look-ahead (the
    // tangent is 7.8 degrees off the lane there). Grazing the detour sphere, going round and
    // the release are all smooth.
    CHECK(sharpest > 0.9903);
    CHECK(smoothest_after_entry > 0.9990);  // 2.5 degrees a tick at the very most
}

TEST_CASE("an agent exactly on the axis through the obstacle picks a side once", "[preference][detour]") {
    const Vec3 start{0.0, 0.0, 0.0};  // inside the look-ahead
    const Vec3 goal{0.0, 500.0, 0.0};
    const auto checked = [&](Scene& scene, std::uint32_t a) {
        const Preference p = scene.prefer(a);
        const Vec3 c = school_obstacle - scene.agents[a].point;
        const Vec3 m = scene.memory[a].detour_normal;
        CHECK(scene.memory[a].detour_obstacle == 1);
        CHECK_THAT(length(m), WithinAbs(1.0, 1e-12));
        CHECK_THAT(dot(m, normalized(c)), WithinAbs(0.0, 1e-12));
        const Vec3 heading = normalized(p.velocity);
        CHECK_THAT(distance_to_line(scene.agents[a].point, heading, school_obstacle),
                   WithinAbs(49.55, 1e-7));
        CHECK_THAT(length(p.velocity), WithinRel(13.3, 1e-12));
        return heading;
    };

    SECTION("alone, with nothing to go by: a fixed direction, the same every time") {
        Scene one, two;
        for (Scene* scene : {&one, &two}) {
            scene->add_agent(9, start, goal);
            scene->add_obstacle(1, school_obstacle, 42.0);
            scene->link();
        }
        const Vec3 first = checked(one, 0);
        const Vec3 second = checked(two, 0);
        CHECK(first == second);
        CHECK(one.memory[0].detour_normal == two.memory[0].detour_normal);
        // And it is kept: the next tick does not choose again.
        const Vec3 normal = one.memory[0].detour_normal;
        CHECK(checked(one, 0) == first);
        CHECK(one.memory[0].detour_normal == normal);
    }
    SECTION("the persistent lateral axis decides before the hash") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(9, start, goal);
        scene.add_obstacle(1, school_obstacle, 42.0);
        scene.link();
        scene.memory[a].lateral_axis = {0.0, 0.0, 1.0};
        const Vec3 heading = checked(scene, a);
        CHECK(heading.z > 0.1);
        CHECK_THAT(heading.x, WithinAbs(0.0, 1e-12));
    }
    SECTION("in a group: away from the centroid, and not re-chosen when the geometry tips") {
        Scene scene;
        const std::uint32_t group = scene.add_group(1, goal, plain_style());
        const std::uint32_t a = scene.add_agent(9, start, goal, group);
        scene.add_agent(10, start + Vec3{12.0, 0.0, 0.0}, goal + Vec3{12.0, 0.0, 0.0}, group);
        scene.add_obstacle(1, school_obstacle, 42.0);
        scene.link();
        scene.memory[a].lateral_axis = {0.0, 0.0, 1.0};  // outranked by the group
        const Vec3 heading = checked(scene, a);
        CHECK(heading.x < -0.1);  // the other member is at +x
        const Vec3 normal = scene.memory[a].detour_normal;

        // Nudge it across the axis, to where its own aim line would now pass on the +x side.
        scene.agents[a].position.x = 0.02;
        scene.agents[a].point.x = 0.02;
        scene.link();
        const Vec3 after = checked(scene, a);
        CHECK(scene.memory[a].detour_normal == normal);
        CHECK(after.x < -0.1);
    }
}

TEST_CASE("detour: what is and is not routed round", "[preference][detour]") {
    const Vec3 start{0.0, 0.0, 3.0};
    const Vec3 goal{0.0, 400.0, 3.0};
    SECTION("an obstacle moving in the agent's rest frame is left to avoidance") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, start, goal);
        scene.add_obstacle(1, {0.0, 150.0, 0.0}, 30.0, {1.0, 0.0, 0.0});
        scene.link();
        const Preference p = scene.prefer(a);
        CHECK(p.phase == Phase::Transit);
        CHECK(scene.memory[a].detour_obstacle == no_id);
        CHECK_THAT(p.velocity.y, WithinAbs(13.3, 1e-9));
    }
    SECTION("beyond the look-ahead nothing happens yet") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, start, {0.0, 900.0, 3.0});
        scene.add_obstacle(1, {0.0, 500.0, 0.0}, 30.0);  // 20 s * 13.3 m/s = 266 m
        scene.link();
        CHECK(scene.prefer(a).phase == Phase::Transit);
        scene.agents[a].position.y = scene.agents[a].point.y = 240.0;
        CHECK(scene.prefer(a).phase == Phase::Detour);
    }
    SECTION("a line that clears the detour radius is not touched; release has hysteresis") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, {38.0, 0.0, 0.0}, {38.0, 400.0, 0.0});
        scene.add_obstacle(1, {0.0, 150.0, 0.0}, 30.0);  // rho = 37.55
        scene.link();
        CHECK(scene.prefer(a).phase == Phase::Transit);
        CHECK(scene.memory[a].detour_obstacle == no_id);
        // Latched from a blocked line, the same clear line 0.45 m out keeps the latch
        // (release needs 0.5 m), and the heading is left alone because it is outside the cone.
        scene.agents[a].position.x = scene.agents[a].point.x = 37.0;
        scene.agents[a].target.position.x = 37.0;
        CHECK(scene.prefer(a).phase == Phase::Detour);
        scene.agents[a].position.x = scene.agents[a].point.x = 38.0;
        scene.agents[a].target.position.x = 38.0;
        const Preference held = scene.prefer(a);
        CHECK(held.phase == Phase::Detour);
        CHECK(held.velocity.x == 0.0);
        scene.agents[a].position.x = scene.agents[a].point.x = 38.1;
        scene.agents[a].target.position.x = 38.1;
        CHECK(scene.prefer(a).phase == Phase::Transit);
        CHECK(scene.memory[a].detour_obstacle == no_id);
    }
    SECTION("a goal inside the keep-out is reported and the preference left alone") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, start, {0.0, 150.0, 35.0});
        const std::uint32_t obstacle = scene.add_obstacle(1, {0.0, 150.0, 0.0}, 30.0);
        scene.link();
        const Preference p = scene.prefer(a);
        CHECK(p.goal_inside_keep_out);
        CHECK(p.reason == Reason::GoalInsideKeepOut);
        CHECK(p.route_blocker == BodyRef{Entity::Contact, obstacle});
        CHECK(p.velocity == p.goal_velocity);
        CHECK_FALSE(p.goal_near_obstacle);
    }
    SECTION("a goal inside the detour radius that can be held is not a fault") {
        // 3.7 m clear of the surface: inside rho (30 + 3.3 + 1 + 0.25 + 3 = 37.55 m from the
        // centre), outside what an agent holding there has to keep.
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, start, {0.0, 150.0, 37.0});
        const std::uint32_t obstacle = scene.add_obstacle(1, {0.0, 150.0, 0.0}, 30.0);
        scene.link();
        const Preference p = scene.prefer(a);
        CHECK_FALSE(p.goal_inside_keep_out);
        CHECK(p.goal_near_obstacle);
        CHECK(p.reason != Reason::GoalInsideKeepOut);
        CHECK_FALSE(p.route_blocked);
        CHECK(p.route_blocker == BodyRef{Entity::Contact, obstacle});
        CHECK(p.velocity == p.goal_velocity);  // and nothing is routed round it
    }
    SECTION("a second obstacle across the tangent is chained; out of passes means a new route") {
        Scene scene;
        const std::uint32_t a = scene.add_agent(1, start, goal);
        scene.add_obstacle(1, {0.0, 150.0, 0.0}, 30.0);
        // Clear of the straight line, but across the +z tangent of the first one (which the
        // agent, at z = 3, takes): detour radius 12.55 m about a centre the tangent passes
        // 1.5 m above.
        const std::uint32_t second = scene.add_obstacle(2, {0.0, 60.0, 17.0}, 5.0);
        scene.link();
        const Preference chained = scene.prefer(a);
        CHECK(chained.phase == Phase::Detour);
        CHECK_FALSE(chained.route_blocked);
        const Vec3 heading = normalized(chained.velocity);
        // Clear of both detour spheres (37.55 and 27.55 m) along the line flown.
        CHECK(distance_to_line(start, heading, {0.0, 150.0, 0.0}) > 37.55 - 1e-6);
        CHECK_THAT(distance_to_line(start, heading, {0.0, 60.0, 17.0}), WithinAbs(12.55, 1e-7));
        CHECK(heading.z > 0.0);
        CHECK_THAT(length(chained.velocity), WithinRel(13.3, 1e-12));
        CHECK(scene.memory[a].detour_obstacle == 1);  // the nearest one stays in force

        scene.config.routing.max_detour_passes = 1;
        scene.memory[a] = AgentMemory{};
        const Preference stuck = scene.prefer(a);
        CHECK(stuck.route_blocked);
        CHECK(stuck.reason == Reason::RouteBlocked);
        CHECK(stuck.route_blocker == BodyRef{Entity::Contact, second});
    }
}

// --- Coasting ----------------------------------------------------------------------------

TEST_CASE("no jitter on coasts", "[preference][coast]") {
    Scene scene;
    const Vec3 direction = normalized(Vec3{0.6, 0.7, -0.2});
    const std::uint32_t a = scene.add_agent(3, {}, direction * 5000.0);
    scene.link();
    // Accelerate to cruise with the point mass, then watch a long coast.
    int coasting_since = -1;
    Vec3 axis{};
    for (int tick = 0; tick < 20 * 60; ++tick) {
        const Preference p = scene.prefer(a);
        const AgentMemory& m = scene.memory[a];
        if (m.coasting && coasting_since < 0) {
            coasting_since = tick;
            axis = m.lateral_axis;
        }
        if (coasting_since >= 0) {
            // Once coasting it stays coasting: the request never leaves the deadband, no
            // feedforward appears, and nothing in Memory drifts.
            CHECK(m.coasting);
            CHECK(p.feedforward == Vec3{});
            CHECK(length(p.velocity - scene.agents[a].velocity) <= 0.05);
            CHECK(m.lateral_axis == axis);
            CHECK(p.phase == Phase::Transit);
        }
        const Vec3 acc = scene.fly(a, p);
        if (coasting_since >= 0) {
            CHECK(acc == Vec3{});
        }
    }
    REQUIRE(coasting_since > 0);
    CHECK(coasting_since < 20 * 15);
    CHECK(length(scene.agents[a].velocity) > 13.2);

    SECTION("the deadband has hysteresis") {
        const Preference p = scene.prefer(a);
        AgentView& view = scene.agents[a];
        view.velocity = p.velocity - direction * 0.07;  // between one and two deadbands
        scene.memory[a].coasting = true;
        scene.prefer(a);
        CHECK(scene.memory[a].coasting);
        scene.memory[a].coasting = false;
        scene.prefer(a);
        CHECK_FALSE(scene.memory[a].coasting);
        view.velocity = p.velocity - direction * 0.11;
        scene.memory[a].coasting = true;
        scene.prefer(a);
        CHECK_FALSE(scene.memory[a].coasting);
    }
}

TEST_CASE("an agent without a usable target keeps its velocity", "[preference][coast]") {
    Scene scene;
    const std::uint32_t group = scene.add_group(1, {0.0, 100.0, 0.0}, Style::loose());
    const std::uint32_t a = scene.add_agent(1, {}, {0.0, 100.0, 0.0}, group);
    scene.add_agent(2, {5.0, 0.0, 0.0}, {5.0, 100.0, 0.0}, group);
    scene.add_obstacle(1, {0.0, 60.0, 0.0}, 10.0);
    scene.link();
    scene.agents[a].velocity = {1.0, 20.0, -2.0};  // even above the cap: it is not ours to change
    for (const Status status : {Status::StaleTarget, Status::MissingTarget, Status::Valid}) {
        scene.agents[a].target.status = status;
        scene.agents[a].target.has_goal = false;
        const Preference p = scene.prefer(a);
        CHECK(p.velocity == scene.agents[a].velocity);
        CHECK(p.feedforward == Vec3{});
        CHECK(p.cohesion == Vec3{});
        CHECK_FALSE(p.wants_hold);
        CHECK(scene.memory[a].coasting);
        CHECK(scene.memory[a].detour_obstacle == no_id);
        CHECK(p.reason == (status == Status::StaleTarget     ? Reason::TargetStale
                           : status == Status::MissingTarget ? Reason::TargetMissing
                                                             : Reason::NoGoal));
    }
}

// --- Flock -----------------------------------------------------------------------------

TEST_CASE("flock terms: bounded, faded, mirrored", "[preference][flock]") {
    Scene scene;
    Style style = plain_style();
    const std::uint32_t group = scene.add_group(1, {0.0, 1000.0, 0.0}, style);
    const Vec3 far{0.0, 1000.0, 0.0};
    const std::uint32_t a = scene.add_agent(1, {0.0, 0.0, 0.0}, far, group);
    const std::uint32_t b = scene.add_agent(2, {6.0, 0.0, 0.0}, far + Vec3{12.0, 0.0, 0.0}, group);
    const std::uint32_t c = scene.add_agent(3, {0.0, 0.0, 20.0}, far + Vec3{0.0, 0.0, 12.0}, group);
    scene.add_agent(4, {0.0, 0.0, 100.0}, far, group);  // out of range
    scene.agents[b].velocity = {0.0, 4.0, 0.0};
    scene.agents[c].velocity = {0.0, 4.0, 0.0};
    scene.link();
    const Traits traits{};
    const double cruise = 13.3, limit = 0.25 * cruise;

    const FlockTerms t = flock_terms(scene.world, a, style, traits, cruise, 1.0);
    // Cohesion toward the neighbours' centroid (3, 0, 10), alignment toward their velocity,
    // separation away from the one inside the spacing.
    CHECK(t.cohesion.x > 0.0);
    CHECK(t.cohesion.z > 0.0);
    CHECK_THAT(t.cohesion.x / t.cohesion.z, WithinRel(0.3, 1e-9));
    CHECK_THAT(t.alignment.y, WithinRel(0.7 * 0.4 * 4.0, 1e-12));
    CHECK_THAT(t.separation.x, WithinRel(-0.7 * 0.5 * limit * 0.5, 1e-12));
    CHECK(t.separation.z == 0.0);
    CHECK(length(t.cohesion) <= 0.7 * 0.3 * limit + 1e-12);
    CHECK(length(t.total) <= limit + 1e-12);

    // The pair inside the spacing push each other apart by exact mirror images.
    Style only_separation = style;
    only_separation.cohesion = 0.0;
    only_separation.alignment = 0.0;
    const FlockTerms ta = flock_terms(scene.world, a, only_separation, traits, cruise, 1.0);
    const FlockTerms tb = flock_terms(scene.world, b, only_separation, traits, cruise, 1.0);
    CHECK(ta.total == -tb.total);

    // Bounded however extreme the inputs.
    scene.agents[b].velocity = {0.0, 400.0, 0.0};
    scene.agents[b].position = {0.01, 0.0, 0.0};
    const FlockTerms extreme = flock_terms(scene.world, a, style, traits, cruise, 1.0);
    CHECK_THAT(length(extreme.alignment), WithinRel(limit, 1e-12));
    CHECK(length(extreme.separation) <= limit + 1e-12);
    CHECK_THAT(length(extreme.total), WithinRel(limit, 1e-12));

    // Faded with the berth, removed by rigidity, absent without neighbours or cruise.
    const FlockTerms half = flock_terms(scene.world, a, only_separation, traits, cruise, 0.5);
    const FlockTerms full = flock_terms(scene.world, a, only_separation, traits, cruise, 1.0);
    CHECK_THAT(length(half.separation), WithinRel(0.5 * length(full.separation), 1e-12));
    CHECK(flock_terms(scene.world, a, style, traits, cruise, 0.0).total == Vec3{});
    Style rigid = style;
    rigid.rigidity = 1.0;
    CHECK(flock_terms(scene.world, a, rigid, traits, cruise, 1.0).total == Vec3{});
    CHECK(flock_terms(scene.world, a, style, traits, 0.0, 1.0).total == Vec3{});
    CHECK(flock_terms(scene.world, 3, style, traits, cruise, 1.0).total == Vec3{});
    // Members of other groups, and Excluded bodies, never count.
    scene.agents[b].body = false;
    scene.agents[c].group = npos;
    CHECK(flock_terms(scene.world, a, style, traits, cruise, 1.0).total == Vec3{});
}

TEST_CASE("flock: a formation on its stations is not pulled off them", "[preference][flock]") {
    Scene scene;
    Style style = plain_style();
    style.spacing = 12.0;
    const std::uint32_t group = scene.add_group(1, {}, style, GroupMode::Formation);
    // Three members exactly on an asymmetric set of slots.
    const std::uint32_t a = scene.add_agent(1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, group);
    scene.add_agent(2, {15.0, 0.0, 0.0}, {15.0, 0.0, 0.0}, group);
    scene.add_agent(3, {15.0, 14.0, 0.0}, {15.0, 14.0, 0.0}, group);
    scene.link();
    const FlockTerms on_station = flock_terms(scene.world, a, style, Traits{}, 13.3, 1.0);
    CHECK_THAT(length(on_station.total), WithinAbs(0.0, 1e-12));
    // The same layout as a school in transit does feel its neighbours' centroid.
    scene.group_inputs[group].mode = GroupMode::School;
    CHECK(length(flock_terms(scene.world, a, style, Traits{}, 13.3, 1.0).cohesion) > 0.1);
    // A formation member that has drifted is drawn back toward the pattern.
    scene.group_inputs[group].mode = GroupMode::Formation;
    scene.agents[a].position = {-4.0, 0.0, 0.0};
    CHECK(flock_terms(scene.world, a, style, Traits{}, 13.3, 1.0).cohesion.x > 0.05);
}

// --- Route and corridor ------------------------------------------------------------------

TEST_CASE("route: waypoints in order, side by side, inside the corridor", "[preference][route]") {
    Scene scene;
    const Vec3 berth{200.0, 200.0, 0.0};
    const std::uint32_t group = scene.add_group(1, berth, plain_style());
    const std::uint32_t a = scene.add_agent(1, {0.0, 0.0, 0.0}, berth + Vec3{0.0, 0.0, 6.0}, group);
    scene.waypoints = {
            Waypoint{},  // not this group's
            Waypoint{{0.0, 100.0, 0.0}, 10.0, 5.0},
            Waypoint{{200.0, 100.0, 0.0}, 4.0, infinity},
    };
    scene.group_inputs[group].first_waypoint = 1;
    scene.group_inputs[group].waypoint_count = 2;
    scene.link();
    const Group& g = scene.group_inputs[group];
    AgentMemory& m = scene.memory[a];
    AgentView& view = scene.agents[a];

    // First run: toward waypoint 0, shifted by the slot offset across the run. The run is
    // measured from where the frame origin would be with this member on station, (0, 0, -6),
    // so the member's own line to its aim is parallel to it.
    RouteAim aim = route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 0);
    CHECK_FALSE(aim.final_leg);
    const Vec3 run = normalized(Vec3{0.0, 100.0, 6.0});
    CHECK_THAT(dot(aim.position - Vec3{0.0, 100.0, 0.0}, run), WithinAbs(0.0, 1e-12));
    CHECK_THAT(length(aim.position - Vec3{0.0, 100.0, 0.0}), WithinAbs(6.0 * run.y, 1e-12));
    CHECK_THAT(dot(normalized(aim.position - view.point), run), WithinAbs(1.0, 1e-12));
    CHECK(aim.speed_cap == 5.0);
    CHECK(aim.has_corridor);
    CHECK(aim.corridor_radius == 10.0);
    CHECK(aim.velocity == Vec3{});

    // The whole preference honours the waypoint's speed cap, and heads for the shifted aim.
    const Preference p = scene.prefer(a);
    CHECK_THAT(p.cruise, WithinAbs(5.0, 1e-12));
    CHECK_THAT(length(p.velocity), WithinRel(5.0, 1e-12));
    CHECK_THAT(dot(normalized(p.velocity), run), WithinAbs(1.0, 1e-12));
    CHECK(p.reason == Reason::SpeedCap);
    CHECK(p.feedforward == Vec3{});
    CHECK_FALSE(p.wants_hold);
    CHECK_THAT(p.distance, WithinRel(length(view.target.position), 1e-12));

    // On station beside the track the aim stays abreast: the offset does not collapse.
    view.point = {0.0, 60.0, 6.0};
    aim = route_aim(g, scene.waypoints, view, m);
    CHECK(aim.position == Vec3{0.0, 100.0, 6.0});
    // Reached within min(corridor radius, spacing) = 10 m of the aim, but no earlier than
    // where a turn onto the next run begins inside that run's corridor: this member's lane
    // lies 3.2 m from the axis of the next run (below), whose corridor of 4 m pushes back
    // from 3.6 m, and the turn is a right angle, so sqrt(3.6^2 - 3.2^2) = 1.649 m.
    CHECK(aim.has_turn);
    CHECK_THAT(aim.turn_across, WithinAbs(3.2, 1e-12));
    CHECK(aim.turn_radius == 4.0);
    CHECK_THAT(aim.reach, WithinAbs(std::sqrt(3.6 * 3.6 - 3.2 * 3.2), 1e-9));
    view.point = {0.0, 90.5, 6.0};
    route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 0);
    view.point = {0.0, 98.3, 6.0};
    route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 0);
    {
        // With no corridor on the next run nothing holds the turn back: 10 m.
        std::vector<Waypoint> open_next = scene.waypoints;
        open_next[2].corridor_radius = infinity;
        AgentMemory copy = m;
        view.point = {0.0, 89.0, 6.0};
        RouteAim open_aim = route_aim(g, open_next, view, copy);
        CHECK(copy.waypoint_index == 0);
        CHECK_FALSE(open_aim.has_turn);
        CHECK(open_aim.reach == 10.0);
        view.point = {0.0, 90.5, 6.0};
        route_aim(g, open_next, view, copy);
        CHECK(copy.waypoint_index == 1);
    }
    view.point = {0.0, 98.5, 6.0};
    aim = route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 1);
    // Second run, along +X: the slot offset (z = 6) is cut to 0.8 of the 4 m corridor.
    CHECK_FALSE(aim.final_leg);
    CHECK_THAT(aim.position.x, WithinAbs(200.0, 1e-12));
    CHECK_THAT(aim.position.z, WithinAbs(3.2, 1e-12));
    CHECK(aim.corridor_from == Vec3{0.0, 100.0, 0.0});
    CHECK(aim.corridor_to == Vec3{200.0, 100.0, 0.0});
    CHECK(aim.speed_cap == infinity);

    // Inside the corridor nothing is changed; near its wall the outward part is removed and
    // an inward speed added; beyond the wall it is reported.
    bool limited = true;
    Vec3 v = corridor_limit(aim, {50.0, 100.0, 3.0}, {10.0, 0.0, 2.0}, 1.0, limited);
    CHECK_FALSE(limited);
    CHECK(v == Vec3{10.0, 0.0, 2.0});
    v = corridor_limit(aim, {50.0, 100.0, 3.9}, {10.0, 0.0, 2.0}, 1.0, limited);
    CHECK(limited);
    CHECK_THAT(v.x, WithinAbs(10.0, 1e-12));
    CHECK_THAT(v.z, WithinAbs(-0.3, 1e-9));  // (3.9 - 3.6) / 1 s inward
    v = corridor_limit(aim, {50.0, 100.0, -3.9}, {10.0, 0.0, 2.0}, 1.0, limited);
    CHECK(limited);
    CHECK_THAT(v.z, WithinAbs(2.3, 1e-9));  // already heading in: kept, plus the pull
    CHECK_FALSE(outside_corridor(aim, {50.0, 100.0, 3.9}));
    CHECK(outside_corridor(aim, {50.0, 104.1, 0.0}));
    CHECK(outside_corridor(aim, {-5.0, 100.0, 0.0}));  // before the start of the run
    RouteAim open;
    CHECK_FALSE(outside_corridor(open, {1e6, 0.0, 0.0}));
    CHECK(corridor_limit(open, {1e6, 0.0, 0.0}, {1.0, 2.0, 3.0}, 1.0, limited) == Vec3{1.0, 2.0, 3.0});

    // Crossing the plane through the waypoint counts even when it is missed sideways.
    view.point = {200.5, 100.0, 30.0};
    aim = route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 2);
    CHECK(aim.final_leg);
    CHECK(aim.position == view.target.position);
    CHECK_FALSE(aim.has_corridor);
    // It never goes back.
    view.point = {0.0, 0.0, 0.0};
    aim = route_aim(g, scene.waypoints, view, m);
    CHECK(m.waypoint_index == 2);
    CHECK(aim.final_leg);
}

// --- Composition -------------------------------------------------------------------------

TEST_CASE("cruise speed is the smallest cap in force", "[preference][compose]") {
    Scene scene;
    Style style = plain_style();
    const std::uint32_t group = scene.add_group(1, {0.0, 500.0, 0.0}, style);
    const std::uint32_t a = scene.add_agent(1, {}, {0.0, 500.0, 0.0}, group);
    scene.link();
    Traits traits{};
    scene.memory[a].leg_length = 500.0;
    CHECK(cruise_speed(scene.world, a, traits, infinity) == 13.3);
    traits.speed_factor = 0.97;
    CHECK_THAT(cruise_speed(scene.world, a, traits, infinity), WithinRel(13.3 * 0.97, 1e-12));
    CHECK(cruise_speed(scene.world, a, traits, 6.0) == 6.0);
    scene.group_inputs[group].style.cruise_speed = 4.0;
    CHECK(cruise_speed(scene.world, a, traits, 6.0) == 4.0);
    scene.group_inputs[group].style.cruise_speed = infinity;
    // The weak agent of A02: the leg cap, 7.75 m/s, by its own braking.
    scene.agents[a].planning.arrival_brake = 0.3;
    CHECK_THAT(cruise_speed(scene.world, a, traits, infinity), WithinAbs(7.746, 0.001));
    // No goal: the leg cap never applies.
    scene.agents[a].target.has_goal = false;
    CHECK_THAT(cruise_speed(scene.world, a, traits, infinity), WithinRel(13.3 * 0.97, 1e-12));
}

TEST_CASE("composition: style cannot steer into an obstacle, and the cap comes last", "[preference][compose]") {
    Scene scene;
    Style style = plain_style();
    style.cohesion = 1.0;
    style.alignment = 1.0;
    style.separation = 1.0;
    style.rigidity = 0.0;
    build_school(scene, style);
    // Give everyone a velocity that makes the flock terms as large as they get.
    for (std::uint32_t k = 0; k < scene.agents.size(); ++k) {
        scene.agents[k].velocity = {k % 2 == 0 ? 6.0 : -6.0, 10.0, k % 3 == 0 ? 5.0 : -5.0};
        scene.agents[k].point_velocity = scene.agents[k].velocity;
    }
    scene.link();
    bool any_flock = false;
    int deflected = 0;
    for (std::uint32_t k = 0; k < scene.agents.size(); ++k) {
        INFO("agent " << scene.agent_inputs[k].id);
        const Preference p = scene.prefer(k);
        any_flock = any_flock || length(p.cohesion + p.alignment + p.separation) > 1.0;
        CHECK(length(p.cohesion + p.alignment + p.separation) <= 0.25 * p.cruise * 3.0);
        CHECK(length(p.velocity) <= p.cruise * (1.0 + 1e-12));
        // Whatever the style added, the heading does not enter the tangent cone of an
        // obstacle inside the look-ahead (every row but the last).
        if (scene.agents[k].position.y > -24.0) {
            ++deflected;
            CHECK(p.phase == Phase::Detour);
            const Vec3 heading = normalized(p.velocity);
            CHECK(distance_to_line(scene.agents[k].point, heading, school_obstacle) > 49.55 - 1e-6);
        }
    }
    CHECK(deflected == 24);
    CHECK(any_flock);
}

TEST_CASE("composition: a moving frame is the rest frame of the cap and of the arrival", "[preference][compose]") {
    Scene scene;
    const Vec3 frame_velocity{3.0, 0.0, -1.0};
    const std::uint32_t group = scene.add_group(1, {0.0, 500.0, 0.0}, plain_style());
    scene.groups[group].velocity = frame_velocity;
    const std::uint32_t a = scene.add_agent(1, {}, {0.0, 500.0, 0.0}, group);
    scene.link();
    Preference p = scene.prefer(a);
    CHECK_THAT(length(p.velocity - frame_velocity), WithinRel(13.3, 1e-12));
    CHECK_THAT((p.velocity - frame_velocity).y, WithinRel(13.3, 1e-12));
    CHECK(p.phase == Phase::Transit);
    CHECK_THAT(scene.memory[a].leg_length, WithinRel(500.0, 1e-12));

    // On the arrival curve the closing speed is the curve's, on top of the slot's velocity,
    // with the curve's own deceleration fed forward against the direction of approach.
    scene.agents[a].position = scene.agents[a].point = {0.0, 490.0, 0.0};
    p = scene.prefer(a);
    const double curve = arrival_speed(10.0, 1.2, 1.25);
    CHECK(p.phase == Phase::Approach);
    CHECK(p.reason == Reason::ArrivalBraking);
    CHECK_THAT((p.velocity - frame_velocity).y, WithinRel(curve, 1e-12));
    CHECK_THAT(p.feedforward.y, WithinRel(-arrival_deceleration(curve, 1.2, 1.25), 1e-12));
    CHECK(p.feedforward.x == 0.0);
    CHECK_FALSE(scene.memory[a].coasting);  // never while a feedforward is being tracked
    CHECK_THAT(scene.memory[a].leg_length, WithinRel(500.0, 1e-12));  // the longest seen

    // On the slot, matching the frame: hold is offered.
    scene.agents[a].position = scene.agents[a].point = {0.0, 499.9, 0.0};
    scene.agents[a].velocity = scene.agents[a].point_velocity = frame_velocity;
    p = scene.prefer(a);
    CHECK(p.wants_hold);
    CHECK_THAT(p.distance, WithinAbs(0.1, 1e-9));
    // Drifted out of the tolerance but not out of the hold allowance: only a holder stays.
    scene.agents[a].position = scene.agents[a].point = {0.0, 499.35, 0.0};
    CHECK_FALSE(scene.prefer(a).wants_hold);
    scene.memory[a].holding = true;
    CHECK(scene.prefer(a).wants_hold);
    scene.agents[a].position = scene.agents[a].point = {0.0, 499.2, 0.0};
    CHECK_FALSE(scene.prefer(a).wants_hold);
}

TEST_CASE("the sidestep is no faster than the way to the berth, and ends", "[preference][compose]") {
    // 102, stalled 1.2 m short of its berth beside 101, which is in its way.
    Scene scene;
    const std::uint32_t group = scene.add_group(1, {}, plain_style());
    scene.add_agent(101, {12, 0, 0}, {12, 40, 0}, group);
    const std::uint32_t agent = scene.add_agent(102, {0, 0, 0}, {0, 1.2, 0}, group);
    scene.link();
    AgentMemory& m = scene.memory[agent];
    m.leg_length = 400.0;
    m.stall_stage = 4;
    m.limiter_kind = Entity::Agent;
    m.limiter_id = 101;
    m.progress_tick = 100;
    m.side_count = 1;
    m.sides[0].kind = Entity::Agent;
    m.sides[0].other = 101;
    m.sides[0].side = {-1, 0, 0};
    const Progress& progress = scene.config.progress;
    const Tick tried = static_cast<Tick>(
            (progress.blocked_after + 3.0 * progress.flip_cooldown) / tick_dt + 0.5);

    // It was 0.3 of cruise, 4 m/s, where the arrival curve asks for well under one.
    scene.world.tick = 100 + tried - 1;
    const Preference tries = scene.prefer(agent);
    REQUIRE(tries.cruise > 13.0);
    REQUIRE(length(tries.goal_velocity) < 1.0);
    CHECK_THAT(length(tries.sidestep), WithinRel(length(tries.goal_velocity), 1e-12));
    CHECK(tries.sidestep.x < 0.0);
    CHECK(tries.squeeze);

    // Everything was tried: the way to the berth is all that is left of the preference.
    scene.world.tick = 100 + tried;
    const Preference rests = scene.prefer(agent);
    CHECK(rests.sidestep == Vec3{});
    CHECK_FALSE(rests.squeeze);
    CHECK(length(rests.goal_velocity) > 0.0);

    // Far from the berth it is the share of cruise it always was.
    scene.world.tick = 100 + tried - 1;
    scene.agents[agent].target.position = {0, 300, 0};
    const Preference far = scene.prefer(agent);
    CHECK_THAT(length(far.sidestep), WithinRel(progress.sidestep_fraction * far.cruise, 1e-12));
}

TEST_CASE("an agent that makes room stops when it has made enough", "[preference][compose]") {
    Scene scene;
    const std::uint32_t group = scene.add_group(1, {}, plain_style());
    scene.add_agent(101, {0, 0, 0}, {0, 40, 0}, group);
    const std::uint32_t agent = scene.add_agent(102, {10, 0, 0}, {10, 30, 0}, group);
    scene.link();
    AgentMemory& m = scene.memory[agent];
    m.leg_length = 400.0;
    m.stand_off_id = 101;
    m.stand_off_tick = 100;
    scene.world.tick = 100;
    const Preference first = scene.prefer(agent);
    CHECK(first.velocity.x > 2.0);
    CHECK(std::fabs(first.velocity.y) < 1e-9);
    // Ten seconds at the sidestep speed took it 37 m away.
    const Tick last = 100 + static_cast<Tick>(2.0 * scene.config.progress.flip_cooldown / tick_dt);
    double furthest = 0.0;
    while (scene.world.tick + 1 < last) {
        scene.fly(agent, scene.prefer(agent));
        furthest = std::max(furthest, length(scene.agents[agent].position));
    }
    INFO("furthest " << furthest << " m");
    CHECK(furthest > 18.0);
    CHECK(furthest < 3.0 * 6.6 + 1.0);  // the velocity lags the curve by the response time
    CHECK(length(scene.agents[agent].velocity) < 0.2);
}

TEST_CASE("the lateral axis is carried perpendicular to the heading", "[preference][compose]") {
    Scene scene;
    const std::uint32_t a = scene.add_agent(1, {}, {0.0, 400.0, 0.0});
    scene.link();
    scene.memory[a].lateral_axis = normalized(Vec3{1.0, 1.0, 0.0});
    scene.prefer(a);
    CHECK_THAT(scene.memory[a].lateral_axis.x, WithinAbs(1.0, 1e-12));
    CHECK_THAT(scene.memory[a].lateral_axis.y, WithinAbs(0.0, 1e-12));
    // Turn the leg: the axis follows, staying a unit vector across the new heading.
    scene.agents[a].target.position = {300.0, 300.0, 0.0};
    const Preference p = scene.prefer(a);
    const Vec3 axis = scene.memory[a].lateral_axis;
    CHECK_THAT(length(axis), WithinAbs(1.0, 1e-12));
    CHECK_THAT(dot(axis, normalized(p.velocity)), WithinAbs(0.0, 1e-12));
    CHECK(axis.x > 0.0);
    // Barely moving (on the slot): the axis is not spun by the direction of a tiny error.
    scene.agents[a].target.position = {0.0, 0.0, 0.01};
    scene.prefer(a);
    CHECK(scene.memory[a].lateral_axis == axis);
}
