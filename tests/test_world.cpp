// Module "world": resolve, membership and limits, tested on their own. Lookups that belong to
// other modules (canonical order) are replaced by hand-written id orders.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "flightweave/flightweave.h"
#include "hashing.h"
#include "planning_limits.h"
#include "membership.h"
#include "model.h"
#include "resolve.h"

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Approx;

namespace {

void check_vec(Vec3 actual, Vec3 expected, double tolerance = 1e-12) {
    CHECK(actual.x == Approx(expected.x).margin(tolerance));
    CHECK(actual.y == Approx(expected.y).margin(tolerance));
    CHECK(actual.z == Approx(expected.z).margin(tolerance));
}

// Quarter turn about +Z: body X becomes reference Y.
Quat quarter_turn_z() {
    const double h = std::sqrt(0.5);
    return {h, 0, 0, h};
}

Agent make_agent(Id id, Vec3 position, Id group = no_id) {
    Agent agent;
    agent.id = id;
    agent.group = group;
    agent.position = position;
    agent.proxy.radius = 3.3;
    agent.ability.max_speed = 14;
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 2;
    return agent;
}

Group make_group(Id id, GroupMode mode = GroupMode::School) {
    Group group;
    group.id = id;
    group.mode = mode;
    return group;
}

// A small world resolved the way step() does it. Inputs must already be in ascending id.
struct Scene {
    std::vector<Agent> agents;
    std::vector<Group> groups;
    std::vector<Contact> contacts;
    Config config{};
    std::vector<AgentView> agent_views;
    std::vector<GroupView> group_views;
    std::vector<ContactView> contact_views;

    void resolve() {
        Snapshot world;
        world.agents = agents;
        world.groups = groups;
        world.contacts = contacts;
        std::vector<std::uint32_t> a(agents.size()), g(groups.size()), c(contacts.size());
        for (std::uint32_t i = 0; i < a.size(); ++i) a[i] = i;
        for (std::uint32_t i = 0; i < g.size(); ++i) g[i] = i;
        for (std::uint32_t i = 0; i < c.size(); ++i) c[i] = i;
        agent_views.assign(agents.size(), AgentView{});
        group_views.assign(groups.size(), GroupView{});
        contact_views.assign(contacts.size(), ContactView{});
        resolve_contacts(world, c, contact_views);
        resolve_agents(world, a, agent_views);
        resolve_groups(world, config, g, agent_views, contact_views, group_views);
        link_groups(agent_views, group_views);
    }

    const GroupView* group_of(std::size_t agent) const {
        const std::uint32_t index = agent_views[agent].group;
        return index == npos ? nullptr : &group_views[index];
    }
};

bool same_bytes(const AgentMemory& a, const AgentMemory& b) {
    return std::memcmp(&a, &b, sizeof(AgentMemory)) == 0;
}

}  // namespace

// --- resolve ---------------------------------------------------------------------------

TEST_CASE("world: contacts are advanced by their age and traffic widens", "[world][resolve]") {
    Scene scene;
    Contact rock;
    rock.id = 1;
    rock.kind = ContactKind::Obstacle;
    rock.position = {0, 250, 0};
    rock.velocity = {1, 0, 0};
    rock.proxy.radius = 42;
    rock.margin = 0.5;
    rock.age = 2.0;
    rock.velocity_uncertainty = 3;  // ignored for an obstacle
    rock.acceleration_bound = 3;
    Contact ship;
    ship.id = 2;
    ship.kind = ContactKind::Traffic;
    ship.position = {-80, 370, 0};
    ship.velocity = {10, 0, 0};
    ship.proxy.radius = 8;
    ship.age = 0.5;
    ship.velocity_uncertainty = 0.4;
    ship.acceleration_bound = 0.2;
    scene.contacts = {rock, ship};
    scene.resolve();

    const ContactView& a = scene.contact_views[0];
    CHECK(a.in == &scene.contacts[0]);
    CHECK(a.obstacle);
    check_vec(a.position, {2, 250, 0});
    check_vec(a.velocity, {1, 0, 0});
    CHECK(a.radius == 42);
    CHECK(a.margin == 0.5);
    CHECK(a.growth == 0);
    CHECK(a.growth2 == 0);
    CHECK(a.age_growth == 0);

    const ContactView& b = scene.contact_views[1];
    CHECK_FALSE(b.obstacle);
    check_vec(b.position, {-75, 370, 0});
    CHECK(b.growth == 0.4);
    CHECK(b.growth2 == 0.2);
    CHECK(b.age_growth == Approx(0.4 * 0.5 + 0.2 * 0.25 / 2));
}

TEST_CASE("world: agent kinematics of the origin and of the guided point", "[world][resolve]") {
    Scene scene;
    Agent a = make_agent(7, {10, 20, 30});
    a.velocity = {1, 2, 3};
    a.orientation = quarter_turn_z();
    a.angular_velocity = {0, 0, 0.5};
    a.control_point = {2, 0, 0};
    a.spacing = 9;
    Agent lost = make_agent(8, {});
    lost.ability.authority = 0;
    Agent silent = make_agent(9, {});
    silent.feedback.status = PilotStatus::NoControl;
    Agent drifting = make_agent(10, {});
    drifting.state = FlightState::Uncontrolled;
    Agent locked = make_agent(11, {});
    locked.state = FlightState::Excluded;
    scene.agents = {a, lost, silent, drifting, locked};
    scene.resolve();

    const AgentView& v = scene.agent_views[0];
    CHECK(v.in == &scene.agents[0]);
    CHECK(v.guided);
    CHECK(v.body);
    CHECK(v.group == npos);
    check_vec(v.arm, {0, 2, 0});
    check_vec(v.point, {10, 22, 30});
    // w x arm = (0, 0, 0.5) x (0, 2, 0) = (-1, 0, 0)
    check_vec(v.point_velocity, {0, 2, 3});
    CHECK(v.radius == 3.3);
    CHECK(v.spacing == 9);

    CHECK_FALSE(scene.agent_views[1].guided);
    CHECK(scene.agent_views[1].body);
    CHECK_FALSE(scene.agent_views[2].guided);
    CHECK_FALSE(scene.agent_views[3].guided);
    CHECK(scene.agent_views[3].body);
    CHECK_FALSE(scene.agent_views[4].guided);
    CHECK_FALSE(scene.agent_views[4].body);
}

TEST_CASE("world: group frames from tracks and anchors", "[world][resolve]") {
    Scene scene;
    Agent leader = make_agent(1, {100, 0, 0});
    leader.velocity = {0, 5, 0};
    leader.orientation = quarter_turn_z();
    leader.angular_velocity = {0, 0, 0.1};
    leader.state = FlightState::Excluded;  // still a valid anchor
    scene.agents = {leader};

    Contact ship;
    ship.id = 5;
    ship.kind = ContactKind::Traffic;
    ship.position = {0, 0, 50};
    ship.velocity = {2, 0, 0};
    ship.proxy.radius = 10;
    ship.age = 1.0;
    scene.contacts = {ship};

    Group track = make_group(10);
    track.frame.position = {1, 2, 3};
    track.frame.velocity = {4, 0, 0};
    track.frame.acceleration = {0, 2, 0};
    track.frame.orientation = quarter_turn_z();
    track.frame.angular_velocity = {0, 0, 0.3};
    track.frame.age = 0.5;
    Group stale = track;
    stale.id = 11;
    stale.frame.age = 0.75;  // above max_target_age 0.5
    Group invalid = track;
    invalid.id = 12;
    invalid.frame.valid = false;
    Group on_agent = make_group(13, GroupMode::Escort);
    on_agent.frame.anchor_kind = Entity::Agent;
    on_agent.frame.anchor = 1;
    on_agent.frame.position = {9, 9, 9};  // ignored with an anchor
    on_agent.frame.valid = false;          // likewise: the anchor is the track
    Group on_contact = make_group(14, GroupMode::Escort);
    on_contact.frame.anchor_kind = Entity::Contact;
    on_contact.frame.anchor = 5;
    Group orphan = make_group(15, GroupMode::Escort);
    orphan.frame.anchor_kind = Entity::Agent;
    orphan.frame.anchor = 99;
    Group orphan_contact = make_group(16, GroupMode::Escort);
    orphan_contact.frame.anchor_kind = Entity::Contact;
    orphan_contact.frame.anchor = 1;  // an agent id is not a contact id
    scene.groups = {track, stale, invalid, on_agent, on_contact, orphan, orphan_contact};
    scene.resolve();

    const GroupView& t = scene.group_views[0];
    CHECK(t.in == &scene.groups[0]);
    CHECK(t.target_status == Status::Valid);
    check_vec(t.position, {1 + 4 * 0.5, 2 + 2 * 0.125, 3});
    check_vec(t.velocity, {4, 1, 0});
    check_vec(t.acceleration, {0, 2, 0});
    CHECK(t.orientation == quarter_turn_z());
    check_vec(t.angular_velocity, {0, 0, 0.3});

    CHECK(scene.group_views[1].target_status == Status::StaleTarget);
    CHECK(scene.group_views[2].target_status == Status::MissingTarget);
    check_vec(scene.group_views[2].position, {});

    const GroupView& a = scene.group_views[3];
    CHECK(a.target_status == Status::Valid);
    check_vec(a.position, {100, 0, 0});
    check_vec(a.velocity, {0, 5, 0});
    check_vec(a.acceleration, {});
    CHECK(a.orientation == quarter_turn_z());
    check_vec(a.angular_velocity, {0, 0, 0.1});

    const GroupView& c = scene.group_views[4];
    CHECK(c.target_status == Status::Valid);
    check_vec(c.position, {2, 0, 50});  // advanced by the contact's age
    check_vec(c.velocity, {2, 0, 0});

    CHECK(scene.group_views[5].target_status == Status::MissingTarget);
    CHECK(scene.group_views[6].target_status == Status::MissingTarget);
}

TEST_CASE("world: a track exactly at the age limit is not stale", "[world][resolve]") {
    Scene scene;
    Group g = make_group(1);
    g.frame.age = scene.config.routing.max_target_age;
    scene.groups = {g};
    scene.resolve();
    CHECK(scene.group_views[0].target_status == Status::Valid);
}

TEST_CASE("world: linking agents to groups and group statistics", "[world][resolve]") {
    Scene scene;
    scene.groups = {make_group(3), make_group(8), make_group(20)};
    scene.groups[1].style.spacing = 15;
    Agent a = make_agent(1, {0, 0, 0}, 8);
    a.velocity = {1, 0, 0};
    Agent b = make_agent(2, {6, 0, 0}, 8);
    b.velocity = {3, 0, 0};
    b.spacing = 7;
    Agent c = make_agent(3, {0, 9, 0}, 8);
    c.state = FlightState::Uncontrolled;  // a body: counted
    c.velocity = {2, 3, 0};
    Agent d = make_agent(4, {500, 500, 500}, 8);
    d.state = FlightState::Excluded;  // not a body: not counted
    Agent e = make_agent(5, {1, 1, 1}, 77);  // unknown group
    Agent f = make_agent(6, {1, 1, 1});      // no group
    Agent g = make_agent(7, {4, 4, 4}, 3);
    scene.agents = {a, b, c, d, e, f, g};
    scene.resolve();

    CHECK(scene.agent_views[0].group == 1);
    CHECK(scene.agent_views[3].group == 1);
    CHECK(scene.agent_views[4].group == npos);
    CHECK(scene.agent_views[5].group == npos);
    CHECK(scene.agent_views[6].group == 0);

    CHECK(scene.agent_views[0].spacing == 15);  // the group's
    CHECK(scene.agent_views[1].spacing == 7);   // its own
    CHECK(scene.agent_views[5].spacing == 0);   // no group to take one from

    const GroupView& g8 = scene.group_views[1];
    CHECK(g8.members == 3);
    check_vec(g8.centroid, {2, 3, 0});
    check_vec(g8.mean_velocity, {2, 1, 0});
    CHECK(scene.group_views[0].members == 1);
    check_vec(scene.group_views[0].centroid, {4, 4, 4});
    CHECK(scene.group_views[2].members == 0);
    check_vec(scene.group_views[2].centroid, {});
}

TEST_CASE("world: the centroid follows an origin shift to rounding", "[world][resolve]") {
    const Vec3 shift{1e5, -2e5, 3e5};
    Scene near, far;
    near.groups = {make_group(1)};
    far.groups = {make_group(1)};
    for (Id id = 1; id <= 30; ++id) {
        const double k = static_cast<double>(id);
        const Vec3 p{12.0 * (k - 3 * std::floor(k / 3)), 12.0 * std::floor(k / 6), 0.37 * k};
        near.agents.push_back(make_agent(id, p, 1));
        far.agents.push_back(make_agent(id, p + shift, 1));
    }
    near.resolve();
    far.resolve();
    check_vec(far.group_views[0].centroid - shift, near.group_views[0].centroid, 1e-9);
}

TEST_CASE("world: a slot in a moving, rotating frame", "[world][target]") {
    Scene scene;
    Group g = make_group(1, GroupMode::Formation);
    g.frame.position = {100, 0, 0};
    g.frame.velocity = {0, 5, 0};
    g.frame.acceleration = {0.1, 0, 0};
    g.frame.orientation = quarter_turn_z();
    g.frame.angular_velocity = {0, 0, 0.5};
    scene.groups = {g};
    Agent a = make_agent(1, {0, 0, 0}, 1);
    a.has_slot = true;
    a.slot = {4, 0, 2};
    scene.agents = {a};
    scene.resolve();

    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    CHECK(t.status == Status::Valid);
    CHECK(t.has_goal);
    check_vec(t.offset, {4, 0, 2});
    // r = R s = (0, 4, 2); w x r = (0,0,.5) x (0,4,2) = (-2, 0, 0); w x (w x r) = (0,-1,0)
    check_vec(t.position, {100, 4, 2});
    check_vec(t.velocity, {-2, 5, 0});
    check_vec(t.acceleration, {0.1, -1, 0});
    check_vec(t.rest_velocity, {0, 5, 0});
    CHECK(t.anchor_kind == Entity::None);
    CHECK(t.anchor == no_id);
    CHECK_FALSE(memory.has_virtual_slot);  // a given slot is not latched as a virtual one

    // Same rule as the public helpers.
    check_vec(t.position, point_position(g.frame.position, g.frame.orientation, a.slot));
    check_vec(t.velocity, point_velocity(g.frame.velocity, g.frame.orientation,
                                         g.frame.angular_velocity, a.slot));
}

TEST_CASE("world: a school member keeps its offset from the centroid", "[world][target]") {
    Scene scene;
    Group g = make_group(1, GroupMode::School);
    g.frame.position = {0, 500, 0};
    g.frame.orientation = quarter_turn_z();
    scene.groups = {g};
    Agent a = make_agent(1, {-6, 0, 0}, 1);
    a.control_point = {0, 0, 1};
    Agent b = make_agent(2, {6, 0, 0}, 1);
    scene.agents = {a, b};
    scene.resolve();

    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    CHECK(t.status == Status::Valid);
    CHECK(t.has_goal);
    CHECK(memory.has_virtual_slot);
    // The guided point is at (-6, 0, 1), the centroid at the origin: the shape is carried
    // over to the frame origin unchanged, whatever the frame's attitude.
    check_vec(t.position, {-6, 500, 1});
    check_vec(rotate(g.frame.orientation, memory.virtual_slot), {-6, 0, 1});
    check_vec(t.offset, memory.virtual_slot);

    // Latched: moving within the group later does not move the slot.
    scene.agents[0].position = {-30, 40, 0};
    scene.resolve();
    const Target again = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    check_vec(again.position, {-6, 500, 1});

    // A new leg captures the present offset.
    begin_leg(memory);
    CHECK_FALSE(memory.has_virtual_slot);
    const Target next = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    // centroid is now (-12, 20, 0); the point (-30, 40, 1)
    check_vec(next.position, {-18, 520, 1});
}

TEST_CASE("world: a group of one flies to the frame origin", "[world][target]") {
    Scene scene;
    Group g = make_group(1, GroupMode::School);
    g.frame.position = {7, 8, 9};
    scene.groups = {g};
    scene.agents = {make_agent(1, {50, 50, 50}, 1)};
    scene.resolve();
    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    CHECK(t.status == Status::Valid);
    check_vec(t.position, {7, 8, 9});
}

TEST_CASE("world: escort stations on the shell around a moving leader", "[world][target]") {
    Scene scene;
    Agent leader = make_agent(1, {100, 100, 0});
    leader.velocity = {3, 0, 0};
    Agent escort = make_agent(2, {100, 130, 40}, 5);
    Agent centred = make_agent(3, {100, 100, 0}, 5);  // exactly on the leader
    scene.agents = {leader, escort, centred};
    Group g = make_group(5, GroupMode::Escort);
    g.frame.anchor_kind = Entity::Agent;
    g.frame.anchor = 1;
    g.standoff = 20;
    scene.groups = {g};
    scene.resolve();

    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[1], scene.group_of(1), memory, 9);
    CHECK(t.status == Status::Valid);
    CHECK(t.has_goal);
    CHECK(memory.has_virtual_slot);
    // Bearing (0, 30, 40) / 50 at 20 m.
    check_vec(t.position, {100, 112, 16});
    check_vec(t.velocity, {3, 0, 0});
    check_vec(t.rest_velocity, {3, 0, 0});  // "stopped" means matching the leader
    CHECK(t.anchor_kind == Entity::Agent);
    CHECK(t.anchor == 1);

    // The station rides with the leader, it is not a fixed point.
    scene.agents[0].position = {400, 100, 0};
    scene.resolve();
    const Target later = resolve_target(scene.agent_views[1], scene.group_of(1), memory, 9);
    check_vec(later.position, {400, 112, 16});

    // No bearing of its own: still a station at the standoff distance, never the origin.
    AgentMemory centred_memory;
    scene.agents[0].position = {100, 100, 0};
    scene.resolve();
    const Target c =
            resolve_target(scene.agent_views[2], scene.group_of(2), centred_memory, 9);
    CHECK(c.status == Status::Valid);
    CHECK(length(c.offset) == Approx(20));
    CHECK(length(c.position - Vec3{100, 100, 0}) == Approx(20));
}

TEST_CASE("world: a missing or stale target is never a position", "[world][target]") {
    Scene scene;
    Group stale = make_group(1);
    stale.frame.position = {10, 10, 10};
    stale.frame.velocity = {1, 1, 1};
    stale.frame.age = 5;
    Group invalid = make_group(2);
    invalid.frame.valid = false;
    invalid.frame.position = {10, 10, 10};
    Group orphan = make_group(3, GroupMode::Escort);
    orphan.frame.anchor_kind = Entity::Contact;
    orphan.frame.anchor = 42;
    orphan.standoff = 10;
    scene.groups = {stale, invalid, orphan};
    Agent a = make_agent(1, {1, 2, 3}, 1);
    a.has_slot = true;
    a.slot = {5, 5, 5};
    Agent b = make_agent(2, {1, 2, 3}, 2);
    Agent c = make_agent(3, {1, 2, 3}, 3);
    Agent d = make_agent(4, {1, 2, 3}, 99);  // unknown group
    d.has_destination = true;                // ignored: it has a group
    d.destination = {7, 7, 7};
    scene.agents = {a, b, c, d};
    scene.resolve();

    const Status expected[4] = {Status::StaleTarget, Status::MissingTarget,
                                Status::MissingTarget, Status::MissingTarget};
    for (std::size_t i = 0; i < 4; ++i) {
        AgentMemory memory;
        const Target t = resolve_target(scene.agent_views[i], scene.group_of(i), memory, 1);
        CHECK(t.status == expected[i]);
        CHECK_FALSE(t.has_goal);
        CHECK(t.position == Vec3{});
        CHECK(t.velocity == Vec3{});
        CHECK(t.acceleration == Vec3{});
        CHECK(t.rest_velocity == Vec3{});
        CHECK_FALSE(memory.has_virtual_slot);  // nothing is captured without a frame
    }
    CHECK(scene.group_of(3) == nullptr);
}

TEST_CASE("world: ungrouped agents", "[world][target]") {
    Scene scene;
    Agent a = make_agent(1, {1, 2, 3});
    a.has_destination = true;
    a.destination = {80, 0, 0};
    Agent b = make_agent(2, {1, 2, 3});
    scene.agents = {a, b};
    scene.resolve();

    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[0], nullptr, memory, 1);
    CHECK(t.status == Status::Valid);
    CHECK(t.has_goal);
    check_vec(t.position, {80, 0, 0});
    CHECK(t.velocity == Vec3{});
    CHECK(t.rest_velocity == Vec3{});
    CHECK(t.anchor_kind == Entity::None);

    const Target none = resolve_target(scene.agent_views[1], nullptr, memory, 1);
    CHECK(none.status == Status::Valid);
    CHECK_FALSE(none.has_goal);
}

TEST_CASE("world: a body that is not flown does not latch a virtual slot", "[world][target]") {
    Scene scene;
    scene.groups = {make_group(1)};
    Agent a = make_agent(1, {-5, 0, 0}, 1);
    a.state = FlightState::Uncontrolled;
    scene.agents = {a, make_agent(2, {5, 0, 0}, 1)};
    scene.resolve();
    AgentMemory memory;
    const Target t = resolve_target(scene.agent_views[0], scene.group_of(0), memory, 1);
    CHECK(t.status == Status::Valid);
    check_vec(t.position, {-5, 0, 0});
    CHECK_FALSE(memory.has_virtual_slot);
}

// --- membership ------------------------------------------------------------------------

namespace {

// Memory holding the given agents (ascending id) as if committed.
// (Held in a vector: Memory is too large for the stack.)
std::vector<Memory> remembered(const std::vector<AgentMemory>& agents,
                                   const std::vector<GroupMemory>& groups = {}) {
    std::vector<Memory> holder(1);
    Memory& memory = holder[0];
    memory.started = true;
    memory.agent_count = static_cast<std::uint32_t>(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) memory.agents[i] = agents[i];
    memory.group_count = static_cast<std::uint32_t>(groups.size());
    for (std::size_t i = 0; i < groups.size(); ++i) memory.groups[i] = groups[i];
    return holder;
}

// An agent memory in mid-flight, with every latch set to something recognisable.
AgentMemory busy_memory(Id id, Id group, std::uint32_t revision) {
    AgentMemory m;
    m.id = id;
    m.group = group;
    m.group_revision = revision;
    m.guided = true;
    m.has_plan = true;
    m.order = OrderKind::Velocity;
    m.plan_tick = 41;
    m.brake_tick = 43;
    m.schedule_count = 1;
    m.schedule[0] = {0.5, 0.25, 0};
    m.rest_velocity = {1, 0, 0};
    m.fallback_brake = 1.7;
    m.planned_position = {3, 4, 5};
    m.planned_velocity = {6, 7, 8};
    m.intent_velocity = {9, 9, 9};
    m.lateral_axis = {0, 0, 1};
    m.has_virtual_slot = true;
    m.virtual_slot = {1, 2, 3};
    m.waypoint_index = 2;
    m.leg_length = 480;
    m.detour_obstacle = 900;
    m.detour_normal = {0, 1, 0};
    m.best_remaining = 120;
    m.progress_tick = 30;
    m.stall_stage = 3;
    m.has_flipped = true;
    m.flip_tick = 35;
    m.limiter_kind = Entity::Contact;
    m.limiter_id = 900;
    m.holding = true;
    m.hold_since = 20;
    m.inside = true;
    m.arrived = true;
    m.authority_scale = 0.64;
    m.derated = true;
    m.derated_tick = 12;
    m.side_count = 1;
    m.sides[0].kind = Entity::Agent;
    m.sides[0].other = 5;
    m.sides[0].side = {1, 0, 0};
    return m;
}

}  // namespace

TEST_CASE("world: fresh agent memory", "[world][membership]") {
    const AgentMemory m = fresh_agent_memory(17, 99);
    AgentMemory expected;
    expected.id = 17;
    expected.lateral_axis = hashed_unit_vector(99, 17, no_id, channel::lateral_axis);
    CHECK(m == expected);
    CHECK_FALSE(m.has_plan);
    CHECK(m.authority_scale == 1.0);
}

TEST_CASE("world: a new leg resets the leg and keeps the motion", "[world][membership]") {
    AgentMemory m = busy_memory(1, 2, 3);
    m.stand_off_id = 7;
    m.stand_off_tick = 90;
    m.last_to_target = {1.0f, 2.0f, 3.0f};
    const AgentMemory before = m;
    begin_leg(m);

    CHECK_FALSE(m.has_virtual_slot);
    CHECK(m.virtual_slot == Vec3{});
    CHECK(m.waypoint_index == 0);
    CHECK(m.leg_length == 0);
    CHECK(m.detour_obstacle == no_id);
    CHECK(m.detour_normal == Vec3{});
    CHECK(m.best_remaining == infinity);
    CHECK(m.progress_tick == 0);
    CHECK(m.stall_stage == 0);
    CHECK_FALSE(m.has_flipped);
    CHECK(m.flip_tick == 0);
    CHECK(m.limiter_kind == Entity::None);
    CHECK(m.limiter_id == no_id);
    // An agent that was backing out of a stand-off flew on away from the other one for up to
    // ten seconds after it had been sent somewhere else.
    CHECK(m.stand_off_id == no_id);
    CHECK(m.stand_off_tick == 0);
    CHECK(m.last_to_target == AgentMemory{}.last_to_target);
    CHECK_FALSE(m.holding);
    CHECK(m.hold_since == 0);
    CHECK_FALSE(m.inside);
    CHECK_FALSE(m.arrived);

    // Everything else is as it was: redo the resets on a copy of the original and compare.
    AgentMemory expected = before;
    expected.has_virtual_slot = false;
    expected.virtual_slot = {};
    expected.waypoint_index = 0;
    expected.leg_length = 0;
    expected.detour_obstacle = no_id;
    expected.detour_normal = {};
    expected.best_remaining = infinity;
    expected.progress_tick = 0;
    expected.stall_stage = 0;
    expected.has_flipped = false;
    expected.flip_tick = 0;
    expected.limiter_kind = Entity::None;
    expected.limiter_id = no_id;
    expected.stand_off_id = no_id;
    expected.stand_off_tick = 0;
    expected.last_to_target = AgentMemory{}.last_to_target;
    expected.holding = false;
    expected.hold_since = 0;
    expected.inside = false;
    expected.arrived = false;
    CHECK(m == expected);
    CHECK(m.has_plan);
    CHECK(m.authority_scale == 0.64);
    CHECK(m.side_count == 1);
}

TEST_CASE("world: memory is carried by id and differences become events",
          "[world][membership]") {
    // Before: 1 in A(10), 2 in A, 3 ungrouped, 4 in A, 5 in B(20), 6 in A, 8 in C(30, gone).
    const auto previous_holder = remembered({busy_memory(1, 10, 4), busy_memory(2, 10, 4),
                                      busy_memory(3, no_id, 0), busy_memory(4, 10, 4),
                                      busy_memory(5, 20, 1), busy_memory(6, 10, 4),
                                      busy_memory(8, 30, 2)});
    // Now: 1 stays; 2 moves to B; 3 joins A; 4 leaves; 5 stays but B was retargeted;
    //      6 is gone; 7 is new in B; 8 stays in a group the snapshot no longer has;
    //      9 is new and ungrouped.
    Scene scene;
    scene.groups = {make_group(10), make_group(20)};
    scene.groups[0].revision = 4;
    scene.groups[1].revision = 2;
    scene.agents = {make_agent(1, {}, 10), make_agent(2, {}, 20), make_agent(3, {}, 10),
                    make_agent(4, {}),     make_agent(5, {}, 20), make_agent(7, {}, 20),
                    make_agent(8, {}, 30), make_agent(9, {})};
    scene.resolve();

    std::vector<AgentMemory> out(scene.agents.size());
    std::vector<Event> events(2 * scene.agents.size() + previous_holder[0].agent_count);
    const std::uint32_t count = reconcile_agents(previous_holder[0], scene.agent_views,
                                                 scene.group_views, 77, out, events);

    const std::vector<Event> expected = {
            {EventKind::Disappeared, 6, 10, no_id}, {EventKind::Moved, 2, 10, 20},
            {EventKind::Joined, 3, no_id, 10},      {EventKind::Left, 4, 10, no_id},
            {EventKind::Appeared, 7, no_id, no_id}, {EventKind::Joined, 7, no_id, 20},
            {EventKind::Appeared, 9, no_id, no_id},
    };
    REQUIRE(count == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        INFO("event " << i);
        CHECK(events[i] == expected[i]);
    }

    // 1: unchanged, byte for byte.
    CHECK(same_bytes(out[0], previous_holder[0].agents[0]));

    // 2: moved. New leg, new membership, the plan and the sides carried.
    AgentMemory moved = previous_holder[0].agents[1];
    begin_leg(moved);
    moved.group = 20;
    moved.group_revision = 2;
    CHECK(out[1] == moved);
    CHECK(out[1].has_plan);
    CHECK(out[1].planned_position == Vec3{3, 4, 5});

    // 3: joined.
    CHECK(out[2].group == 10);
    CHECK(out[2].group_revision == 4);
    CHECK_FALSE(out[2].has_virtual_slot);
    CHECK(out[2].has_plan);

    // 4: left.
    CHECK(out[3].group == no_id);
    CHECK(out[3].group_revision == 0);
    CHECK_FALSE(out[3].arrived);

    // 5: same group, new revision: a new leg and no event of its own.
    AgentMemory retargeted = previous_holder[0].agents[4];
    begin_leg(retargeted);
    retargeted.group_revision = 2;
    CHECK(out[4] == retargeted);

    // 7: fresh.
    AgentMemory fresh = fresh_agent_memory(7, 77);
    fresh.group = 20;
    fresh.group_revision = 2;
    CHECK(out[5] == fresh);

    // 8: its group is not in the snapshot. Membership is unchanged, so is the memory.
    CHECK(same_bytes(out[6], previous_holder[0].agents[6]));

    // 9: fresh, no group.
    CHECK(out[7] == fresh_agent_memory(9, 77));
}

TEST_CASE("world: a fresh Memory makes everyone appear", "[world][membership]") {
    const std::vector<Memory> previous_holder(1);
    Scene scene;
    scene.groups = {make_group(1)};
    scene.agents = {make_agent(101, {}, 1), make_agent(102, {}, 1), make_agent(103, {})};
    scene.resolve();
    std::vector<AgentMemory> out(3);
    std::vector<Event> events(6);
    const std::uint32_t count =
            reconcile_agents(previous_holder[0], scene.agent_views, scene.group_views, 5, out, events);
    REQUIRE(count == 5);
    CHECK(events[0] == Event{EventKind::Appeared, 101, no_id, no_id});
    CHECK(events[1] == Event{EventKind::Joined, 101, no_id, 1});
    CHECK(events[2] == Event{EventKind::Appeared, 102, no_id, no_id});
    CHECK(events[3] == Event{EventKind::Joined, 102, no_id, 1});
    CHECK(events[4] == Event{EventKind::Appeared, 103, no_id, no_id});
    CHECK(out[0].id == 101);
    CHECK(out[2].id == 103);
}

TEST_CASE("world: everyone leaving at once", "[world][membership]") {
    const auto previous_holder = remembered({busy_memory(1, 10, 0), busy_memory(2, 10, 0)});
    Scene scene;
    scene.resolve();
    std::vector<AgentMemory> out;
    std::vector<Event> events(2);
    const std::uint32_t count =
            reconcile_agents(previous_holder[0], scene.agent_views, scene.group_views, 5, out, events);
    REQUIRE(count == 2);
    CHECK(events[0] == Event{EventKind::Disappeared, 1, 10, no_id});
    CHECK(events[1] == Event{EventKind::Disappeared, 2, 10, no_id});
}

TEST_CASE("world: split and recombine keeps plans and returns to the group",
          "[world][membership]") {
    // A04 in miniature: 1 and 2 escort group 10; 2 is split off to 20 and comes back.
    Scene scene;
    scene.groups = {make_group(10, GroupMode::Escort), make_group(20, GroupMode::Escort)};
    scene.agents = {make_agent(1, {}, 10), make_agent(2, {}, 10)};
    scene.resolve();
    auto a = remembered({busy_memory(1, 10, 0), busy_memory(2, 10, 0)});
    std::vector<Memory> b(1);
    std::vector<Event> events(8);

    scene.agents[1].group = 20;
    scene.resolve();
    std::uint32_t count = reconcile_agents(
            a[0], scene.agent_views, scene.group_views, 1,
            std::span<AgentMemory>{b[0].agents.data(), 2}, events);
    b[0].agent_count = 2;
    REQUIRE(count == 1);
    CHECK(events[0] == Event{EventKind::Moved, 2, 10, 20});
    CHECK(same_bytes(b[0].agents[0], a[0].agents[0]));
    CHECK(b[0].agents[1].group == 20);
    CHECK(b[0].agents[1].has_plan);
    CHECK(b[0].agents[1].rest_velocity == Vec3{1, 0, 0});  // the certified one, until replaced
    CHECK(b[0].agents[1].side_count == 1);

    scene.agents[1].group = 10;
    scene.resolve();
    count = reconcile_agents(b[0], scene.agent_views, scene.group_views, 1,
                             std::span<AgentMemory>{a[0].agents.data(), 2}, events);
    REQUIRE(count == 1);
    CHECK(events[0] == Event{EventKind::Moved, 2, 20, 10});
    CHECK(a[0].agents[1].group == 10);
    CHECK(same_bytes(a[0].agents[0], b[0].agents[0]));
}

TEST_CASE("world: group memory is carried and reset on a new revision", "[world][membership]") {
    GroupMemory kept;
    kept.id = 10;
    kept.revision = 3;
    kept.ready = true;
    kept.needs_new_route = true;
    kept.has_blocked = true;
    kept.blocked_since = 55;
    GroupMemory bumped = kept;
    bumped.id = 20;
    GroupMemory gone = kept;
    gone.id = 25;
    const auto previous_holder = remembered({}, {kept, bumped, gone});

    Scene scene;
    scene.groups = {make_group(5), make_group(10), make_group(20)};
    scene.groups[0].revision = 9;
    scene.groups[1].revision = 3;
    scene.groups[2].revision = 4;
    scene.resolve();

    std::vector<GroupMemory> out(3);
    std::vector<Event> events(8);
    events[0] = Event{EventKind::Appeared, 1, no_id, no_id};
    const std::uint32_t count = reconcile_groups(previous_holder[0], scene.group_views, out, events, 1);
    REQUIRE(count == 2);
    CHECK(events[0] == Event{EventKind::Appeared, 1, no_id, no_id});  // left alone
    CHECK(events[1] == Event{EventKind::Retargeted, no_id, no_id, 20});

    GroupMemory fresh;
    fresh.id = 5;
    fresh.revision = 9;
    CHECK(out[0] == fresh);
    CHECK(out[1] == kept);
    GroupMemory reset;
    reset.id = 20;
    reset.revision = 4;
    CHECK(out[2] == reset);
}

// --- limits ----------------------------------------------------------------------------

TEST_CASE("world: planning limits of the school drone", "[world][limits]") {
    const Config config;
    const Agent agent = make_agent(1, {});
    const AgentMemory memory;
    const Planning p = planning_limits(agent, memory, config, 0.05, 0.0, {});
    CHECK(p.speed_cap == Approx(13.3));
    CHECK(p.acceleration == Approx(1.8));
    CHECK(p.contingency_brake == Approx(1.7));
    CHECK(p.arrival_brake == Approx(1.2));
    CHECK(p.latency_ticks == 0);
    CHECK(p.response_delay == 0);
    CHECK(p.scale == 1.0);
}

TEST_CASE("world: authority and the remembered scale multiply every limit", "[world][limits]") {
    const Config config;
    Agent agent = make_agent(1, {});
    agent.ability.authority = 0.5;
    agent.ability.response_time = 0.2;
    AgentMemory memory;
    memory.authority_scale = 0.8;
    const Planning p = planning_limits(agent, memory, config, 0.05, 0.0, {});
    CHECK(p.scale == Approx(0.4));
    CHECK(p.speed_cap == Approx(13.3 * 0.4));
    CHECK(p.acceleration == Approx(1.8 * 0.4));
    CHECK(p.contingency_brake == Approx(1.7 * 0.4));
    CHECK(p.arrival_brake == Approx(1.2 * 0.4));
    CHECK(p.response_delay == 0.2);

    // The weak agent of A02.
    Agent weak = make_agent(107, {});
    weak.ability.max_acceleration = 0.5;
    weak.ability.max_braking = 0.5;
    const Planning w = planning_limits(weak, AgentMemory{}, config, 0.05, 0.0, {});
    CHECK(w.acceleration == Approx(0.45));
    CHECK(w.contingency_brake == Approx(0.425));
    CHECK(w.arrival_brake == Approx(0.3));
}

TEST_CASE("world: latency is planned in whole ticks, rounded up", "[world][limits]") {
    const Config config;
    Agent agent = make_agent(1, {});
    const AgentMemory memory;
    const auto ticks = [&](double latency, double age) {
        agent.ability.command_latency = latency;
        return planning_limits(agent, memory, config, 0.05, age, {}).latency_ticks;
    };
    CHECK(ticks(0, 0) == 0);
    CHECK(ticks(0.01, 0) == 1);
    CHECK(ticks(0.05, 0) == 1);
    CHECK(ticks(0.06, 0) == 2);
    CHECK(ticks(0.1, 0) == 2);
    CHECK(ticks(0.15, 0) == 3);
    CHECK(ticks(0.05, 0.05) == 2);
    CHECK(ticks(0.0, 0.02) == 1);
    CHECK(ticks(0.2, 0) == 4);
    CHECK(ticks(0.35, 0) == max_latency_ticks);  // rejected by validation; clamped here
}

TEST_CASE("world: a reported stopping distance lowers the contingency brake",
          "[world][limits]") {
    const Config config;
    Agent agent = make_agent(1, {});
    const AgentMemory memory;
    agent.feedback.has_stopping_distance = true;

    // 10 m/s stopping in 50 m is 1 m/s^2: less than the 1.7 planned.
    agent.feedback.stopping_distance = 50;
    Planning p = planning_limits(agent, memory, config, 0.05, 0.0, {0, 10, 0});
    CHECK(p.contingency_brake == Approx(1.0));
    CHECK(p.arrival_brake == Approx(1.0 * 0.6 / 0.85));
    CHECK(p.acceleration == Approx(1.8));  // only braking is affected

    // 10 m/s in 20 m is 2.5 m/s^2: better than planned, nothing changes.
    agent.feedback.stopping_distance = 20;
    p = planning_limits(agent, memory, config, 0.05, 0.0, {0, 10, 0});
    CHECK(p.contingency_brake == Approx(1.7));

    // Near rest the ratio means nothing; the brake stays positive, at the floor's share.
    agent.feedback.stopping_distance = 1;
    p = planning_limits(agent, memory, config, 0.05, 0.0, {});
    CHECK(p.contingency_brake == Approx(1.7 * config.authority.floor));
    CHECK(p.arrival_brake > 0);

    // A zero distance is no report.
    agent.feedback.stopping_distance = 0;
    p = planning_limits(agent, memory, config, 0.05, 0.0, {0, 10, 0});
    CHECK(p.contingency_brake == Approx(1.7));
}

namespace {

// One guided agent that was ordered `ordered` on the tick before `tick`.
struct FeedbackCase {
    Config config{};
    Agent agent = make_agent(1, {});
    AgentView view{};
    AgentMemory memory{};
    Tick tick = 100;

    FeedbackCase() {
        memory.id = 1;
        memory.has_plan = true;
        memory.order = OrderKind::Velocity;
        memory.plan_tick = tick - 1;
        memory.brake_tick = tick + 1;
        memory.schedule_count = 1;
        memory.schedule[0] = {1.8, 0, 0};
        memory.planned_position = {0, 0, 0};
    }

    bool run(std::uint32_t elapsed = 1) {
        view = AgentView{};
        view.in = &agent;
        view.guided = true;
        view.body = true;
        view.position = agent.position;
        view.velocity = agent.velocity;
        return update_authority(view, memory, config, tick, elapsed, 0.05);
    }
};

}  // namespace

TEST_CASE("world: a pilot that tracks keeps full authority", "[world][limits]") {
    FeedbackCase c;
    c.agent.feedback.status = PilotStatus::Tracking;
    c.agent.feedback.has_achieved_acceleration = true;
    c.agent.feedback.achieved_acceleration = {1.79, 0, 0};
    c.agent.position = {0.05, 0, 0};
    CHECK_FALSE(c.run());
    CHECK(c.memory.authority_scale == 1.0);
    CHECK(c.memory.tracking_error == Approx(0.05));
    CHECK_FALSE(c.memory.derated);
}

TEST_CASE("world: saturation, low achieved acceleration and tracking error derate",
          "[world][limits]") {
    SECTION("saturated") {
        FeedbackCase c;
        c.agent.feedback.status = PilotStatus::Saturated;
        CHECK(c.run());
        CHECK(c.memory.authority_scale == Approx(0.8));
        CHECK(c.memory.derated);
        CHECK(c.memory.derated_tick == 100);
    }
    SECTION("achieved below 60 % of the order") {
        FeedbackCase c;
        c.agent.feedback.has_achieved_acceleration = true;
        c.agent.feedback.achieved_acceleration = {1.0, 0, 0};  // 56 %
        CHECK(c.run());
        CHECK(c.memory.authority_scale == Approx(0.8));
    }
    SECTION("achieved just above the fraction") {
        FeedbackCase c;
        c.agent.feedback.has_achieved_acceleration = true;
        c.agent.feedback.achieved_acceleration = {1.1, 0, 0};  // 61 %
        CHECK_FALSE(c.run());
        CHECK(c.memory.authority_scale == 1.0);
    }
    SECTION("small orders are not judged") {
        FeedbackCase c;
        c.memory.schedule[0] = {0.3, 0, 0};  // below 0.2 * 1.8
        c.agent.feedback.has_achieved_acceleration = true;
        c.agent.feedback.achieved_acceleration = {};
        CHECK_FALSE(c.run());
    }
    SECTION("a Hold plan has no ordered acceleration") {
        FeedbackCase c;
        c.memory.order = OrderKind::Hold;
        c.agent.feedback.has_achieved_acceleration = true;
        c.agent.feedback.achieved_acceleration = {};
        c.agent.position = {0.4, 0, 0};  // inside the hold allowance
        CHECK_FALSE(c.run());
        CHECK(c.memory.tracking_error == 0);
    }
    SECTION("tracking error above half the tolerance") {
        FeedbackCase c;
        c.agent.position = {0.1, 0.1, 0};  // 0.141 m against 0.125 m
        CHECK(c.run());
        CHECK(c.memory.tracking_error == Approx(std::sqrt(0.02)));
        CHECK(c.memory.authority_scale == Approx(0.8));
    }
    SECTION("a plan older than one tick does not predict this instant") {
        FeedbackCase c;
        c.memory.plan_tick = c.tick - 2;
        c.agent.position = {5, 0, 0};
        CHECK_FALSE(c.run(2));
        CHECK(c.memory.tracking_error == 0);
    }
    SECTION("no plan, nothing to compare") {
        FeedbackCase c;
        c.memory.has_plan = false;
        c.agent.position = {5, 0, 0};
        c.agent.feedback.has_achieved_acceleration = true;
        CHECK_FALSE(c.run());
    }
}

TEST_CASE("world: the scale stops at the floor and recovers after the delay",
          "[world][limits]") {
    FeedbackCase c;
    c.agent.feedback.status = PilotStatus::Saturated;
    double expected = 1.0;
    for (int i = 0; i < 12; ++i) {
        CHECK(c.run());
        expected = expected * 0.8 < 0.25 ? 0.25 : expected * 0.8;
        CHECK(c.memory.authority_scale == Approx(expected));
        ++c.tick;
        c.memory.plan_tick = c.tick - 1;
    }
    CHECK(c.memory.authority_scale == 0.25);
    const Tick last_derate = c.tick - 1;
    CHECK(c.memory.derated_tick == last_derate);

    // 1 s (20 ticks) without a derating tick, then 2 % per tick.
    c.agent.feedback.status = PilotStatus::Tracking;
    for (; c.tick < last_derate + 20; ++c.tick) {
        c.memory.plan_tick = c.tick - 1;
        CHECK_FALSE(c.run());
        CHECK(c.memory.authority_scale == 0.25);
    }
    c.memory.plan_tick = c.tick - 1;
    CHECK_FALSE(c.run());
    CHECK(c.memory.authority_scale == 0.25 * 1.02);
    ++c.tick;
    c.memory.plan_tick = c.tick - 1;
    CHECK_FALSE(c.run());
    CHECK(c.memory.authority_scale == 0.25 * 1.02 * 1.02);

    // Never above 1.
    for (int i = 0; i < 200; ++i) {
        ++c.tick;
        c.memory.plan_tick = c.tick - 1;
        CHECK_FALSE(c.run());
    }
    CHECK(c.memory.authority_scale == 1.0);
    CHECK(c.memory.derated);  // history, not state
}

TEST_CASE("world: recovery counts skipped ticks once the delay has passed", "[world][limits]") {
    FeedbackCase c;
    c.memory.authority_scale = 0.5;
    c.memory.derated = true;
    c.memory.derated_tick = 100;
    c.memory.has_plan = false;

    // 5 ticks elapsed ending at age 22: ages 20, 21 and 22 are past the 1 s delay.
    c.tick = 122;
    CHECK_FALSE(c.run(5));
    CHECK(c.memory.authority_scale == Approx(0.5 * 1.02 * 1.02 * 1.02).epsilon(1e-14));

    // All elapsed ticks past the delay.
    c.memory.authority_scale = 0.5;
    c.tick = 200;
    CHECK_FALSE(c.run(4));
    CHECK(c.memory.authority_scale == Approx(0.5 * std::pow(1.02, 4)).epsilon(1e-14));

    // A very long gap simply restores full authority.
    c.memory.authority_scale = 0.5;
    c.tick = 4'000'000'000ULL;
    CHECK_FALSE(c.run(3'000'000'000U));
    CHECK(c.memory.authority_scale == 1.0);

    // Still inside the delay: nothing.
    c.memory.authority_scale = 0.5;
    c.memory.derated_tick = 100;
    c.tick = 110;
    CHECK_FALSE(c.run(10));
    CHECK(c.memory.authority_scale == 0.5);
}

TEST_CASE("world: attainable acceleration along a direction", "[world][limits]") {
    Agent agent = make_agent(1, {});
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 1;
    const Vec3 heading{0, 1, 0};

    CHECK(attainable_acceleration(agent, 1.0, {0, 1, 0}, heading) == Approx(2));
    CHECK(attainable_acceleration(agent, 1.0, {1, 0, 0}, heading) == Approx(2));
    CHECK(attainable_acceleration(agent, 1.0, {0, -1, 0}, heading) == Approx(1));
    // No heading: isotropic.
    CHECK(attainable_acceleration(agent, 1.0, {0, -1, 0}, {}) == Approx(2));
    // The heading need not be a unit vector.
    CHECK(attainable_acceleration(agent, 1.0, {0, -1, 0}, {0, 13, 0}) == Approx(1));
    // In between: on the ellipse through both values.
    const double h = std::sqrt(0.5);
    const double r = attainable_acceleration(agent, 1.0, {h, -h, 0}, heading);
    CHECK(r == Approx(1.0 / std::sqrt(0.5 / 1.0 + 0.5 / 4.0)));
    const double along = -h * r, across = h * r;
    CHECK(along * along / 1.0 + across * across / 4.0 == Approx(1.0));
    // The scale multiplies everything.
    CHECK(attainable_acceleration(agent, 0.5, {0, -1, 0}, heading) == Approx(0.5));
    CHECK(attainable_acceleration(agent, 0.5, {h, -h, 0}, heading) == Approx(0.5 * r));
    CHECK(attainable_acceleration(agent, 0.0, {0, 1, 0}, heading) == 0);
    CHECK(attainable_acceleration(agent, 1.0, {}, heading) == 0);
}

TEST_CASE("world: per-axis limits bound the request in body axes", "[world][limits]") {
    Agent agent = make_agent(1, {});
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 2;
    agent.ability.has_axis_limits = true;
    agent.ability.axis_positive = {2, 0.5, 1};
    agent.ability.axis_negative = {0.25, 0.5, 1};

    // Identity attitude: body axes are reference axes.
    CHECK(attainable_acceleration(agent, 1.0, {1, 0, 0}, {}) == Approx(2));
    CHECK(attainable_acceleration(agent, 1.0, {-1, 0, 0}, {}) == Approx(0.25));
    CHECK(attainable_acceleration(agent, 1.0, {0, 1, 0}, {}) == Approx(0.5));
    CHECK(attainable_acceleration(agent, 1.0, {0, 0, -1}, {}) == Approx(1));
    // Diagonal in X+ Y+: the Y face is reached first, at 0.5 / cos 45.
    const double h = std::sqrt(0.5);
    CHECK(attainable_acceleration(agent, 1.0, {h, h, 0}, {}) == Approx(0.5 / h));
    CHECK(attainable_acceleration(agent, 0.5, {h, h, 0}, {}) == Approx(0.25 / h));
    // The isotropic limit still applies when the box is larger.
    agent.ability.axis_positive = {10, 10, 10};
    CHECK(attainable_acceleration(agent, 1.0, {1, 0, 0}, {}) == Approx(2));

    // Turned a quarter about Z: reference +Y is body +X, reference +X is body -Y.
    agent.ability.axis_positive = {2, 0.5, 1};
    agent.orientation = quarter_turn_z();
    CHECK(attainable_acceleration(agent, 1.0, {0, 1, 0}, {}) == Approx(2));
    CHECK(attainable_acceleration(agent, 1.0, {0, -1, 0}, {}) == Approx(0.25));
    CHECK(attainable_acceleration(agent, 1.0, {1, 0, 0}, {}) == Approx(0.5));
}

TEST_CASE("world: accelerations are shortened, never turned", "[world][limits]") {
    const Config config;
    Agent agent = make_agent(1, {});
    agent.ability.max_braking = 1;
    const Planning planning = planning_limits(agent, AgentMemory{}, config, 0.05, 0.0, {});
    const Vec3 heading{0, 1, 0};

    // Inside: untouched, bit for bit.
    const Vec3 small{0.3, 0.4, 0.5};
    CHECK(clamp_acceleration(agent, planning, config, small, heading) == small);
    CHECK(clamp_acceleration(agent, planning, config, {}, heading) == Vec3{});

    // Forward: 0.9 * 2.
    const Vec3 forward = clamp_acceleration(agent, planning, config, {0, 10, 0}, heading);
    check_vec(forward, {0, 1.8, 0});
    // Against the motion: 0.9 * 1.
    const Vec3 back = clamp_acceleration(agent, planning, config, {0, -10, 0}, heading);
    check_vec(back, {0, -0.9, 0});
    // Any direction: parallel to the request and at 0.9 of what is attainable along it.
    const Vec3 request{3, -4, 12};
    const Vec3 out = clamp_acceleration(agent, planning, config, request, heading);
    check_vec(cross(out, request), {}, 1e-9);
    CHECK(dot(out, request) > 0);
    CHECK(length(out) ==
          Approx(0.9 * attainable_acceleration(agent, planning.scale, request, heading)));

    // A derated agent is clamped to less.
    AgentMemory derated;
    derated.authority_scale = 0.5;
    const Planning less = planning_limits(agent, derated, config, 0.05, 0.0, {});
    check_vec(clamp_acceleration(agent, less, config, {0, 10, 0}, heading), {0, 0.9, 0});
}

TEST_CASE("world: the speed cap is relative to the rest velocity", "[world][limits]") {
    const double dt = 0.05;
    const double cap = 13.3;
    const Vec3 rest{0, 0, 4};

    SECTION("below the cap nothing changes") {
        const Vec3 a{1.8, 0, 0};
        CHECK(limit_speed(a, Vec3{5, 0, 0} + rest, rest, cap, dt) == a);
        // 13.25 + 0.05 * 1 = 13.3: exactly at the cap is allowed.
        const Vec3 b{0.5, 0, 0};
        CHECK(limit_speed(b, Vec3{13.25, 0, 0} + rest, rest, cap, dt) == b);
    }
    SECTION("acceleration along the motion is cut to reach the cap exactly") {
        const Vec3 v = Vec3{13.25, 0, 0} + rest;
        const Vec3 out = limit_speed({1.8, 0, 0}, v, rest, cap, dt);
        check_vec(out, {1.0, 0, 0}, 1e-9);
        CHECK(length(v + out * dt - rest) <= cap + 1e-12);
    }
    SECTION("at the cap an agent can still turn") {
        const Vec3 v = Vec3{cap, 0, 0} + rest;
        const Vec3 a{0, 1.8, 0};
        const Vec3 out = limit_speed(a, v, rest, cap, dt);
        CHECK(length(v + out * dt - rest) <= cap + 1e-12);
        CHECK(length(out) <= length(a));
        CHECK(out.y > 0.99 * a.y);  // nearly all of the turn is kept
        CHECK(out.x < 0);           // and the speed it would have added is taken out
        CHECK(out.x > -0.01);
    }
    SECTION("a mixed request keeps its turning part") {
        const Vec3 v = Vec3{cap, 0, 0} + rest;
        const Vec3 out = limit_speed({1.2, 1.2, 0}, v, rest, cap, dt);
        CHECK(length(v + out * dt - rest) <= cap + 1e-12);
        CHECK(out.y == Approx(1.2).epsilon(0.01));
        CHECK(std::abs(out.x) < 0.01);
    }
    SECTION("above the cap the speed may be kept or lowered, not raised") {
        const Vec3 v = Vec3{15, 0, 0} + rest;
        // Braking: untouched.
        const Vec3 brake{-1.7, 0, 0};
        CHECK(limit_speed(brake, v, rest, cap, dt) == brake);
        // Speeding up: removed.
        const Vec3 out = limit_speed({1.8, 0, 0}, v, rest, cap, dt);
        check_vec(out, {}, 1e-9);
        // Turning: speed kept at 15, not forced down to the cap in one step.
        const Vec3 turn = limit_speed({0, 1.8, 0}, v, rest, cap, dt);
        CHECK(length(v + turn * dt - rest) == Approx(15).epsilon(1e-12));
    }
    SECTION("from rest") {
        const Vec3 out = limit_speed({0, 0, 400}, rest, rest, cap, dt);
        check_vec(out, {0, 0, cap / dt}, 1e-9);
    }
    SECTION("the result is never larger than the request") {
        const Vec3 v = Vec3{9, 9, 3} + rest;  // 13.08 m/s relative
        const Vec3 requests[] = {{1.8, 0, 0},  {0, 1.8, 0},  {0, 0, 1.8},   {1, 1, 1},
                                 {-1, 1.5, 0}, {1.5, -1, 0}, {0.3, 0.3, 1.7}};
        for (const Vec3 a : requests) {
            const Vec3 out = limit_speed(a, v, rest, cap, dt);
            CHECK(length(out) <= length(a) + 1e-12);
            CHECK(length(v + out * dt - rest) <= cap + 1e-12);
        }
    }
    SECTION("no cap") {
        const Vec3 a{100, 0, 0};
        CHECK(limit_speed(a, {50, 0, 0}, {}, infinity, dt) == a);
    }
}

TEST_CASE("world: clamping after the speed limit keeps both bounds", "[world][limits]") {
    // The order planning_limits.h recommends: limit_speed, then clamp_acceleration.
    const Config config;
    Agent agent = make_agent(1, {});
    agent.ability.has_axis_limits = true;
    agent.ability.axis_positive = {2, 0.3, 2};
    agent.ability.axis_negative = {2, 0.3, 2};
    const Planning planning = planning_limits(agent, AgentMemory{}, config, 0.05, 0.0, {});
    const Vec3 v{planning.speed_cap, 0, 0};
    const Vec3 limited = limit_speed({1.5, 1.5, 0}, v, {}, planning.speed_cap, 0.05);
    const Vec3 out = clamp_acceleration(agent, planning, config, limited, v);
    CHECK(length(v + out * 0.05) <= planning.speed_cap + 1e-12);
    CHECK(length(out) <=
          0.9 * attainable_acceleration(agent, planning.scale, out, v) + 1e-12);
    CHECK(std::abs(out.y) <= 0.9 * 0.3 + 1e-12);
}
