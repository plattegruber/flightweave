// Module "foundation": hashing, canonical order and Memory rebase / hash.
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "canonical.h"
#include "flightweave/memory.h"
#include "flightweave/snapshot.h"
#include "flightweave/status.h"
#include "hashing.h"

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Approx;

namespace {

// Small deterministic generator for the tests themselves (not the library's).
struct Lcg {
    std::uint64_t state;
    std::uint64_t next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return state >> 11;
    }
};

template <typename T>
void shuffle(std::vector<T>& items, Lcg& rng) {
    for (std::size_t i = items.size(); i > 1; --i) {
        std::swap(items[i - 1], items[rng.next() % i]);
    }
}

// Memory is a quarter megabyte: keep it off the stack.
class MemoryBox {
public:
    MemoryBox() : memory_(new Memory{}) {}
    explicit MemoryBox(const Memory& value) : memory_(new Memory(value)) {}
    MemoryBox(MemoryBox&& other) noexcept : memory_(other.memory_) { other.memory_ = nullptr; }
    MemoryBox(const MemoryBox&) = delete;
    MemoryBox& operator=(const MemoryBox&) = delete;
    MemoryBox& operator=(MemoryBox&&) = delete;
    ~MemoryBox() { delete memory_; }
    Memory& operator*() const { return *memory_; }
    Memory* operator->() const { return memory_; }

private:
    Memory* memory_;
};

MemoryBox sample_memory() {
    MemoryBox m;
    m->started = true;
    m->tick = 41;
    m->dt = 0.05;
    m->seed = 7;
    m->frame_revision = 3;
    m->agent_count = 3;
    m->group_count = 2;
    for (std::uint32_t i = 0; i < 3; ++i) {
        AgentMemory& a = m->agents[i];
        a.id = 100 + i;
        a.group = 1;
        a.guided = true;
        a.has_plan = true;
        a.order = OrderKind::Velocity;
        a.schedule_count = 1;
        a.schedule[0] = {0.5, -0.25, 0.125};
        a.rest_velocity = {1.0, 2.0, -3.0};
        a.planned_position = {10.0 * i, 20.0, -30.0};
        a.planned_velocity = {4.0, 5.0 + i, 6.0};
        a.intent_velocity = {7.0, 8.0, 9.0 - i};
        a.lateral_axis = {0.0, 0.0, 1.0};
        a.virtual_slot = {1.0, 2.0, 3.0};
        a.detour_normal = {0.0, 1.0, 0.0};
        a.side_count = 1;
        a.sides[0] = {Entity::Agent, 100 + (i + 1) % 3, {1.0, 0.0, 0.0}, 40, false};
    }
    m->groups[0].id = 1;
    m->groups[1].id = 2;
    m->groups[1].ready = true;
    m->dock_count = 1;
    m->docks[0].agent = 101;
    m->docks[0].owner_position = {100.0, 0.0, 1.0};
    m->docks[0].owner_velocity = {2.0, 0.0, 0.0};
    return m;
}

}  // namespace

// --- hashing -----------------------------------------------------------------------------

TEST_CASE("mix is a stable pure function of its ordered arguments", "[foundation][hashing]") {
    // Reference: splitmix64 finaliser f, state = f(seed + G), then f((state ^ word) + G) for
    // a, b and channel. Recomputed here independently of the library.
    const auto f = [](std::uint64_t z) {
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    };
    const std::uint64_t g = 0x9E3779B97F4A7C15ULL;
    const auto reference = [&](std::uint64_t s, std::uint64_t a, std::uint64_t b,
                               std::uint64_t c) {
        std::uint64_t z = f(s + g);
        z = f((z ^ a) + g);
        z = f((z ^ b) + g);
        return f((z ^ c) + g);
    };
    // The first splitmix64 output for seed 0 is a published constant.
    CHECK(f(g) == 0xE220A8397B1DCDAFULL);
    CHECK(mix(0, 0, 0, 0) == reference(0, 0, 0, 0));
    CHECK(mix(42, 101, no_id, channel::speed) == reference(42, 101, no_id, channel::speed));

    CHECK(mix(9, 1, 2, 3) == mix(9, 1, 2, 3));
    CHECK(mix(9, 1, 2, 3) != mix(9, 2, 1, 3));
    CHECK(mix(9, 1, 2, 3) != mix(9, 1, 2, 4));
    CHECK(mix(9, 1, 2, 3) != mix(10, 1, 2, 3));
    CHECK(mix(9, 1, 2, 3) != mix(9, 1, 3, 2));

    // No collisions among a block of nearby inputs.
    std::vector<std::uint64_t> seen;
    for (std::uint64_t a = 0; a < 40; ++a) {
        for (std::uint64_t c = 1; c <= 10; ++c) seen.push_back(mix(1, a, no_id, c));
    }
    std::sort(seen.begin(), seen.end());
    CHECK(std::adjacent_find(seen.begin(), seen.end()) == seen.end());
}

TEST_CASE("unit_interval and signed_unit cover their half-open ranges",
          "[foundation][hashing]") {
    CHECK(unit_interval(0) == 0.0);
    CHECK(unit_interval(~std::uint64_t{0}) < 1.0);
    CHECK(unit_interval(~std::uint64_t{0}) == 1.0 - 0x1.0p-53);
    CHECK(unit_interval(std::uint64_t{1} << 63) == 0.5);
    CHECK(unit_interval(0x7FF) == 0.0);  // only the top 53 bits count

    CHECK(signed_unit(0) == -1.0);
    CHECK(signed_unit(std::uint64_t{1} << 63) == 0.0);
    CHECK(signed_unit(~std::uint64_t{0}) < 1.0);
    CHECK(signed_unit(~std::uint64_t{0}) == 1.0 - 0x1.0p-52);

    double sum = 0;
    for (std::uint64_t i = 0; i < 4096; ++i) sum += unit_interval(mix(3, i, no_id, 2));
    CHECK(sum / 4096 == Approx(0.5).margin(0.03));
}

TEST_CASE("hashed unit vectors are unit, repeatable and spread over the sphere",
          "[foundation][hashing]") {
    Vec3 mean{};
    int octants[8] = {};
    const int n = 4000;
    for (std::uint64_t id = 0; id < static_cast<std::uint64_t>(n); ++id) {
        const Vec3 v = hashed_unit_vector(11, id, no_id, channel::lateral_axis);
        REQUIRE(length(v) == Approx(1.0).margin(1e-12));
        REQUIRE(v == hashed_unit_vector(11, id, no_id, channel::lateral_axis));
        mean = mean + v;
        ++octants[(v.x < 0 ? 1 : 0) | (v.y < 0 ? 2 : 0) | (v.z < 0 ? 4 : 0)];
    }
    CHECK(length(mean) / n < 0.05);
    for (int count : octants) {
        CHECK(count > n / 8 - n / 32);
        CHECK(count < n / 8 + n / 32);
    }
    CHECK(!(hashed_unit_vector(11, 1, no_id, 1) == hashed_unit_vector(12, 1, no_id, 1)));
    CHECK(!(hashed_unit_vector(11, 1, no_id, 1) == hashed_unit_vector(11, 1, no_id, 7)));
    CHECK(!(hashed_unit_vector(11, 1, 2, 7) == hashed_unit_vector(11, 2, 1, 7)));
}

TEST_CASE("perpendicular_unit is the normalised rejection", "[foundation][hashing]") {
    const Vec3 r = perpendicular_unit({0, 0, 2}, {3, 0, 5});
    CHECK(r.x == Approx(1.0));
    CHECK(r.y == Approx(0.0).margin(1e-15));
    CHECK(r.z == Approx(0.0).margin(1e-15));

    const Vec3 axis{1.0, -2.0, 0.5};
    const Vec3 p = perpendicular_unit(axis, {0.3, 0.4, -0.9});
    CHECK(length(p) == Approx(1.0).margin(1e-12));
    CHECK(dot(p, axis) == Approx(0.0).margin(1e-12));
    CHECK(dot(p, Vec3{0.3, 0.4, -0.9}) > 0);  // the nearest one, not its opposite

    CHECK(perpendicular_unit({}, {1, 0, 0}) == Vec3{});
    CHECK(perpendicular_unit({1, 0, 0}, {}) == Vec3{});
    CHECK(perpendicular_unit({1, 0, 0}, {5, 0, 0}) == Vec3{});
    CHECK(perpendicular_unit({1, 0, 0}, {-5, 0, 0}) == Vec3{});
    CHECK(perpendicular_unit({1, 0, 0}, {1, 1e-7, 0}) == Vec3{});          // below 1e-6
    CHECK(perpendicular_unit({1, 0, 0}, {1, 1e-5, 0}).y == Approx(1.0));   // above it
    // Scale of the axis is irrelevant.
    CHECK(perpendicular_unit({1e-20, 0, 0}, {1, 1, 0}).y == Approx(1.0));
    CHECK(perpendicular_unit({1e20, 0, 0}, {1, 1, 0}).y == Approx(1.0));
}

TEST_CASE("hashed_perpendicular is never zero and always perpendicular",
          "[foundation][hashing]") {
    const std::array<Vec3, 6> axes{Vec3{1, 0, 0},     Vec3{0, -3, 0},      Vec3{0, 0, 1e-9},
                                   Vec3{1, 2, 3},     Vec3{-1e12, 5, 0.1}, Vec3{0.2, -0.2, 0.2}};
    for (const Vec3& axis : axes) {
        const Vec3 unit = normalized(axis);
        for (std::uint64_t id = 0; id < 200; ++id) {
            const Vec3 p = hashed_perpendicular(axis, 5, id, id + 1, channel::pair_side);
            REQUIRE(length(p) == Approx(1.0).margin(1e-12));
            REQUIRE(dot(p, unit) == Approx(0.0).margin(1e-9));
            REQUIRE(p == hashed_perpendicular(axis, 5, id, id + 1, channel::pair_side));
        }
    }
    // A broken precondition still yields a finite unit vector.
    CHECK(length(hashed_perpendicular({}, 5, 1, 2, channel::pair_side)) == Approx(1.0));
}

TEST_CASE("traits stay in their documented ranges and are a pure function of seed and id",
          "[foundation][hashing]") {
    bool differ = false;
    for (std::uint64_t id = 0; id < 2000; ++id) {
        const Traits t = base_traits(77, id, 1.0);
        REQUIRE(t.speed_factor > 0.94);
        REQUIRE(t.speed_factor <= 1.0);
        REQUIRE(t.response_factor >= 0.8);
        REQUIRE(t.response_factor <= 1.2);
        REQUIRE(t.spacing_factor >= 0.85);
        REQUIRE(t.spacing_factor <= 1.15);
        REQUIRE(t.detour_factor >= 1.0);
        REQUIRE(t.detour_factor <= 1.25);
        REQUIRE(length(t.lane_offset) < 1.0 + 1e-12);

        const Traits again = base_traits(77, id, 1.0);
        REQUIRE(t.speed_factor == again.speed_factor);
        REQUIRE(t.lane_offset == again.lane_offset);

        // Variation scales the departure from neutral linearly.
        const Traits half = base_traits(77, id, 0.5);
        REQUIRE(half.speed_factor - 1.0 == Approx(0.5 * (t.speed_factor - 1.0)).margin(1e-15));
        REQUIRE(half.response_factor - 1.0 ==
                Approx(0.5 * (t.response_factor - 1.0)).margin(1e-15));
        REQUIRE(half.lane_offset.x == Approx(0.5 * t.lane_offset.x).margin(1e-15));

        const Traits other = base_traits(78, id, 1.0);
        differ = differ || other.speed_factor != t.speed_factor;
    }
    CHECK(differ);

    const Traits neutral = base_traits(77, 5, 0.0);
    CHECK(neutral.speed_factor == 1.0);
    CHECK(neutral.response_factor == 1.0);
    CHECK(neutral.spacing_factor == 1.0);
    CHECK(neutral.detour_factor == 1.0);
    CHECK(length(neutral.lane_offset) == 0.0);

    // The channels are independent: the traits of one agent are not all the same draw.
    const Traits t = base_traits(77, 5, 1.0);
    CHECK((t.speed_factor - 1.0) / -0.06 != (t.detour_factor - 1.0) / 0.25);
}

TEST_CASE("fade_traits blends toward neutral", "[foundation][hashing]") {
    const Traits t = base_traits(1, 9, 1.0);
    const Traits full = fade_traits(t, 1.0);
    CHECK(full.speed_factor == t.speed_factor);
    CHECK(full.response_factor == t.response_factor);
    CHECK(full.spacing_factor == t.spacing_factor);
    CHECK(full.detour_factor == t.detour_factor);
    CHECK(full.lane_offset == t.lane_offset);

    const Traits none = fade_traits(t, 0.0);
    CHECK(none.speed_factor == 1.0);
    CHECK(none.response_factor == 1.0);
    CHECK(none.spacing_factor == 1.0);
    CHECK(none.detour_factor == 1.0);
    CHECK(length(none.lane_offset) == 0.0);

    const Traits half = fade_traits(t, 0.5);
    CHECK(half.speed_factor == Approx(0.5 * (1.0 + t.speed_factor)).epsilon(1e-14));
    CHECK(half.detour_factor == Approx(0.5 * (1.0 + t.detour_factor)).epsilon(1e-14));
    CHECK(half.lane_offset.y == Approx(0.5 * t.lane_offset.y).margin(1e-15));
}

TEST_CASE("Hasher is FNV-1a, order sensitive, and folds negative zero",
          "[foundation][hashing]") {
    Hasher empty;
    CHECK(empty.state == 0xCBF29CE484222325ULL);

    // Published FNV-1a 64 test vector: the single byte 'a' gives af63dc4c8601ec8c; a word
    // is fed as eight bytes, least significant first, so 'a' followed by seven zero bytes.
    Hasher a;
    a.add(std::uint64_t{0x61});
    std::uint64_t expected = 0xAF63DC4C8601EC8CULL;
    for (int i = 0; i < 7; ++i) expected *= 0x100000001B3ULL;
    CHECK(a.state == expected);

    Hasher ab, ba;
    ab.add(std::uint64_t{1});
    ab.add(std::uint64_t{2});
    ba.add(std::uint64_t{2});
    ba.add(std::uint64_t{1});
    CHECK(ab.state != ba.state);

    Hasher pos, neg, one, minus_one;
    pos.add(0.0);
    neg.add(-0.0);
    one.add(1.0);
    minus_one.add(-1.0);
    CHECK(pos.state == neg.state);
    CHECK(one.state != minus_one.state);
    CHECK(one.state != pos.state);

    // Two sign flips must not cancel (they would under a whole-word xor).
    Hasher plus, minus;
    plus.add(Vec3{1.0, 1.0, 0.0});
    minus.add(Vec3{-1.0, -1.0, 0.0});
    CHECK(plus.state != minus.state);

    Hasher v, parts;
    v.add(Vec3{1.5, -0.0, 3.0});
    parts.add(1.5);
    parts.add(0.0);
    parts.add(3.0);
    CHECK(v.state == parts.state);

    Hasher q, q_parts;
    q.add(Quat{0.5, -0.5, 0.5, -0.5});
    q_parts.add(0.5);
    q_parts.add(-0.5);
    q_parts.add(0.5);
    q_parts.add(-0.5);
    CHECK(q.state == q_parts.state);
}

// --- canonical ---------------------------------------------------------------------------

TEST_CASE("order_by_id gives ascending ids whatever the input order",
          "[foundation][canonical]") {
    Lcg rng{123};
    for (std::size_t n : {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{3},
                          std::size_t{17}, std::size_t{256}}) {
        std::vector<Agent> agents(n);
        for (std::size_t i = 0; i < n; ++i) agents[i].id = 1000 + 7 * i;
        for (int round = 0; round < 5; ++round) {
            shuffle(agents, rng);
            std::vector<std::uint32_t> order(n, 99);
            order_by_id(std::span<const Agent>(agents), order);
            for (std::size_t k = 0; k < n; ++k) {
                REQUIRE(agents[order[k]].id == 1000 + 7 * k);
            }
            CHECK(first_duplicate(std::span<const Agent>(agents), order) == npos);
        }
    }

    // Extremes of the id range, and the other two kinds.
    std::vector<Group> groups(4);
    groups[0].id = no_id - 1;
    groups[1].id = 0;
    groups[2].id = std::uint64_t{1} << 63;
    groups[3].id = 5;
    std::array<std::uint32_t, 4> group_order{};
    order_by_id(std::span<const Group>(groups), group_order);
    CHECK(group_order == std::array<std::uint32_t, 4>{1, 3, 2, 0});

    std::vector<Contact> contacts(3);
    contacts[0].id = 30;
    contacts[1].id = 10;
    contacts[2].id = 20;
    std::array<std::uint32_t, 3> contact_order{};
    order_by_id(std::span<const Contact>(contacts), contact_order);
    CHECK(contact_order == std::array<std::uint32_t, 3>{1, 2, 0});
    CHECK(first_duplicate(std::span<const Contact>(contacts), contact_order) == npos);
}

TEST_CASE("duplicate ids are found and ordered by input index", "[foundation][canonical]") {
    std::vector<Agent> agents(6);
    const std::array<Id, 6> ids{5, 3, 9, 3, 1, 9};
    for (std::size_t i = 0; i < 6; ++i) agents[i].id = ids[i];
    std::array<std::uint32_t, 6> order{};
    order_by_id(std::span<const Agent>(agents), order);
    // 1(4) 3(1) 3(3) 5(0) 9(2) 9(5): equal ids keep input order.
    CHECK(order == std::array<std::uint32_t, 6>{4, 1, 3, 0, 2, 5});
    CHECK(first_duplicate(std::span<const Agent>(agents), order) == 2);

    std::vector<Group> groups(3);
    groups[0].id = 2;
    groups[1].id = 1;
    groups[2].id = 2;
    std::array<std::uint32_t, 3> group_order{};
    order_by_id(std::span<const Group>(groups), group_order);
    CHECK(first_duplicate(std::span<const Group>(groups), group_order) == 2);

    std::vector<Contact> contacts(2);
    contacts[0].id = 4;
    contacts[1].id = 4;
    std::array<std::uint32_t, 2> contact_order{};
    order_by_id(std::span<const Contact>(contacts), contact_order);
    CHECK(contact_order == std::array<std::uint32_t, 2>{0, 1});
    CHECK(first_duplicate(std::span<const Contact>(contacts), contact_order) == 1);

    // All equal, larger: still a defined order (input index) and a duplicate at position 1.
    std::vector<Agent> same(50);
    for (Agent& a : same) a.id = 8;
    std::vector<std::uint32_t> same_order(50);
    order_by_id(std::span<const Agent>(same), same_order);
    for (std::uint32_t k = 0; k < 50; ++k) REQUIRE(same_order[k] == k);
    CHECK(first_duplicate(std::span<const Agent>(same), same_order) == 1);

    CHECK(first_duplicate(std::span<const Agent>{}, std::span<const std::uint32_t>{}) == npos);
}

TEST_CASE("lookups find every id and nothing else", "[foundation][canonical]") {
    std::vector<Agent> agents(9);
    std::vector<AgentView> views(9);
    for (std::size_t i = 0; i < 9; ++i) {
        agents[i].id = 10 + 3 * i;
        views[i].in = &agents[i];
    }
    for (std::uint32_t i = 0; i < 9; ++i) CHECK(find_agent(views, 10 + 3 * i) == i);
    CHECK(find_agent(views, 0) == npos);
    CHECK(find_agent(views, 11) == npos);
    CHECK(find_agent(views, 35) == npos);
    CHECK(find_agent(views, no_id) == npos);
    CHECK(find_agent({}, 10) == npos);

    std::vector<Group> groups(2);
    std::vector<GroupView> group_views(2);
    groups[0].id = 1;
    groups[1].id = 4;
    group_views[0].in = &groups[0];
    group_views[1].in = &groups[1];
    CHECK(find_group(group_views, 1) == 0);
    CHECK(find_group(group_views, 4) == 1);
    CHECK(find_group(group_views, 2) == npos);

    std::vector<Contact> contacts(1);
    std::vector<ContactView> contact_views(1);
    contacts[0].id = 77;
    contact_views[0].in = &contacts[0];
    CHECK(find_contact(contact_views, 77) == 0);
    CHECK(find_contact(contact_views, 76) == npos);
    CHECK(find_contact(contact_views, 78) == npos);

    const auto memory = sample_memory();
    CHECK(find_agent_memory(*memory, 100) == 0);
    CHECK(find_agent_memory(*memory, 102) == 2);
    CHECK(find_agent_memory(*memory, 103) == npos);
    // Entries beyond the count are not in use: a default entry there has id no_id.
    CHECK(find_agent_memory(*memory, no_id) == npos);
    CHECK(find_group_memory(*memory, 1) == 0);
    CHECK(find_group_memory(*memory, 2) == 1);
    CHECK(find_group_memory(*memory, 3) == npos);
    const MemoryBox fresh;
    CHECK(find_agent_memory(*fresh, 100) == npos);
    CHECK(find_group_memory(*fresh, 1) == npos);
}

TEST_CASE("decision order is priority descending, then id ascending, guided only",
          "[foundation][canonical]") {
    //                           id  priority  guided
    struct Row {
        Id id;
        std::int32_t priority;
        bool guided;
    };
    const std::array<Row, 8> rows{Row{1, 0, true},   Row{2, 5, true},  Row{3, 0, false},
                                  Row{4, -2, true},  Row{5, 5, true},  Row{6, 0, true},
                                  Row{7, 9, false},  Row{8, -2, true}};
    std::vector<Agent> agents(rows.size());
    std::vector<AgentView> views(rows.size());
    for (std::size_t i = 0; i < rows.size(); ++i) {
        agents[i].id = rows[i].id;
        agents[i].priority = rows[i].priority;
        views[i].in = &agents[i];
        views[i].guided = rows[i].guided;
    }
    std::vector<std::uint32_t> out(rows.size(), npos);
    const std::uint32_t count = decision_order(views, out);
    REQUIRE(count == 6);
    std::vector<Id> ids;
    for (std::uint32_t k = 0; k < count; ++k) ids.push_back(agents[out[k]].id);
    CHECK(ids == std::vector<Id>{2, 5, 1, 6, 4, 8});

    // Extreme priorities do not overflow a comparison.
    agents[0].priority = INT32_MIN;
    agents[1].priority = INT32_MAX;
    CHECK(decision_order(views, out) == 6);
    CHECK(agents[out[0]].id == 2);
    CHECK(agents[out[5]].id == 1);

    CHECK(decision_order({}, out) == 0);

    // Many agents with a few priority levels: a strict (priority desc, id asc) sequence.
    std::vector<Agent> many(200);
    std::vector<AgentView> many_views(200);
    Lcg rng{9};
    for (std::size_t i = 0; i < 200; ++i) {
        many[i].id = i * 2;
        many[i].priority = static_cast<std::int32_t>(rng.next() % 4) - 1;
        many_views[i].in = &many[i];
        many_views[i].guided = rng.next() % 5 != 0;
    }
    std::vector<std::uint32_t> many_out(200);
    const std::uint32_t n = decision_order(many_views, many_out);
    std::uint32_t guided = 0;
    for (const AgentView& v : many_views) guided += v.guided ? 1U : 0U;
    REQUIRE(n == guided);
    for (std::uint32_t k = 0; k < n; ++k) REQUIRE(many_views[many_out[k]].guided);
    for (std::uint32_t k = 1; k < n; ++k) {
        const Agent& a = many[many_out[k - 1]];
        const Agent& b = many[many_out[k]];
        REQUIRE((a.priority > b.priority || (a.priority == b.priority && a.id < b.id)));
    }
}

TEST_CASE("canonical order makes shuffled input indistinguishable",
          "[foundation][canonical]") {
    // The sequence of (id, priority) seen through the order is the same for every shuffle.
    std::vector<Agent> agents(64);
    for (std::size_t i = 0; i < agents.size(); ++i) {
        agents[i].id = 500 - i * 3;
        agents[i].priority = static_cast<std::int32_t>(i % 3);
    }
    const auto digest = [](const std::vector<Agent>& input) {
        std::vector<std::uint32_t> order(input.size());
        order_by_id(std::span<const Agent>(input), order);
        std::vector<AgentView> views(input.size());
        for (std::size_t k = 0; k < input.size(); ++k) {
            views[k].in = &input[order[k]];
            views[k].guided = input[order[k]].id % 2 == 0;
        }
        std::vector<std::uint32_t> decide(input.size());
        const std::uint32_t n = decision_order(views, decide);
        Hasher h;
        for (const AgentView& v : views) h.add(v.in->id);
        for (std::uint32_t k = 0; k < n; ++k) h.add(views[decide[k]].in->id);
        return h.state;
    };
    const std::uint64_t reference = digest(agents);
    Lcg rng{2024};
    for (int round = 0; round < 10; ++round) {
        shuffle(agents, rng);
        CHECK(digest(agents) == reference);
    }
}

// --- memory ------------------------------------------------------------------------------

TEST_CASE("hash(Memory) is stable, sensitive, and agrees with operator==",
          "[foundation][memory]") {
    const auto a = sample_memory();
    const auto b = sample_memory();
    REQUIRE(*a == *b);
    CHECK(hash(*a) == hash(*b));
    CHECK(hash(*a) == hash(*a));
    const MemoryBox blank;  // on the heap: a Memory is a quarter megabyte
    CHECK(hash(*a) != hash(*blank));

    // Entries beyond the counts are ignored by both.
    b->agents[3].id = 999;
    b->agents[200].planned_position = {1, 2, 3};
    b->groups[2].ready = true;
    CHECK(*a == *b);
    CHECK(hash(*a) == hash(*b));

    // Negative zero is equal and hashes equal.
    b->agents[1].planned_position.x = 0.0;
    a->agents[1].planned_position.x = -0.0;
    b->dt = a->dt;
    CHECK(*a == *b);
    CHECK(hash(*a) == hash(*b));

    // One field at a time, across the header, an agent entry and a group entry.
    const std::uint64_t base = hash(*a);
    const auto changed = [&](auto&& edit) {
        auto m = MemoryBox(*a);
        edit(*m);
        const bool differs = !(*m == *a);
        return differs && hash(*m) != base;
    };
    CHECK(changed([](Memory& m) { m.version += 1; }));
    CHECK(changed([](Memory& m) { m.started = false; }));
    CHECK(changed([](Memory& m) { m.tick += 1; }));
    CHECK(changed([](Memory& m) { m.dt = 0.1; }));
    CHECK(changed([](Memory& m) { m.seed ^= 1; }));
    CHECK(changed([](Memory& m) { m.frame_revision += 1; }));
    CHECK(changed([](Memory& m) { m.agent_count = 2; }));
    CHECK(changed([](Memory& m) { m.group_count = 1; }));
    CHECK(changed([](Memory& m) { m.agents[2].id = 103; }));
    CHECK(changed([](Memory& m) { m.agents[0].group = 2; }));
    CHECK(changed([](Memory& m) { m.agents[0].group_revision = 1; }));
    CHECK(changed([](Memory& m) { m.agents[0].guided = false; }));
    CHECK(changed([](Memory& m) { m.agents[0].has_plan = false; }));
    CHECK(changed([](Memory& m) { m.agents[0].order = OrderKind::Hold; }));
    CHECK(changed([](Memory& m) { m.agents[0].plan_tick = 40; }));
    CHECK(changed([](Memory& m) { m.agents[0].brake_tick = 43; }));
    CHECK(changed([](Memory& m) { m.agents[0].schedule_count = 2; }));
    CHECK(changed([](Memory& m) { m.agents[0].schedule[0].z = 1.0; }));
    CHECK(changed([](Memory& m) { m.agents[0].schedule[max_latency_ticks].x = 1.0; }));
    CHECK(changed([](Memory& m) { m.agents[1].rest_velocity.y = -2.0; }));
    CHECK(changed([](Memory& m) { m.agents[1].fallback_brake = 1.7; }));
    CHECK(changed([](Memory& m) { m.agents[1].response_delay = 0.1; }));
    CHECK(changed([](Memory& m) { m.agents[1].hold_allowance = 0.75; }));
    CHECK(changed([](Memory& m) { m.agents[1].planned_position.z = 30.0; }));
    CHECK(changed([](Memory& m) { m.agents[1].planned_velocity.x = 4.5; }));
    CHECK(changed([](Memory& m) { m.agents[1].intent_velocity.y = 8.5; }));
    CHECK(changed([](Memory& m) { m.agents[1].candidate_index = 3; }));
    CHECK(changed([](Memory& m) { m.agents[1].coasting = true; }));
    CHECK(changed([](Memory& m) { m.agents[1].lateral_axis = {1, 0, 0}; }));
    CHECK(changed([](Memory& m) { m.agents[1].has_virtual_slot = true; }));
    CHECK(changed([](Memory& m) { m.agents[1].virtual_slot.x = 2.0; }));
    CHECK(changed([](Memory& m) { m.agents[1].waypoint_index = 1; }));
    CHECK(changed([](Memory& m) { m.agents[1].leg_length = 500.0; }));
    CHECK(changed([](Memory& m) { m.agents[1].detour_obstacle = 900; }));
    CHECK(changed([](Memory& m) { m.agents[1].detour_normal = {0, -1, 0}; }));
    CHECK(changed([](Memory& m) { m.agents[2].best_remaining = 12.0; }));
    CHECK(changed([](Memory& m) { m.agents[2].progress_tick = 5; }));
    CHECK(changed([](Memory& m) { m.agents[2].last_remaining = 12.5f; }));
    CHECK(changed([](Memory& m) { m.agents[2].stall_stage = 2; }));
    CHECK(changed([](Memory& m) { m.agents[2].has_flipped = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].flip_tick = 6; }));
    CHECK(changed([](Memory& m) { m.agents[2].limiter_kind = Entity::Contact; }));
    CHECK(changed([](Memory& m) { m.agents[2].limiter_id = 900; }));
    CHECK(changed([](Memory& m) { m.agents[2].room_owner = 900; }));
    CHECK(changed([](Memory& m) { m.agents[2].room_turns = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].room_offset.y = 4.0; }));
    CHECK(changed([](Memory& m) { m.agents[2].holding = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].hold_since = 7; }));
    CHECK(changed([](Memory& m) { m.agents[2].inside = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].arrived = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].authority_scale = 0.8; }));
    CHECK(changed([](Memory& m) { m.agents[2].tracking_error = 0.1; }));
    CHECK(changed([](Memory& m) { m.agents[2].derated = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].derated_tick = 8; }));
    // The steady-order run of memory_version 2, which decides when an order is judged.
    CHECK(changed([](Memory& m) { m.agents[2].settling = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].settled_order = {0, 1, 0}; }));
    CHECK(changed([](Memory& m) { m.agents[2].settled_tick = 9; }));
    // The route round taken berths of memory_version 4.
    CHECK(changed([](Memory& m) { m.agents[2].berth_blocked = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].berth_direction = 3; }));
    CHECK(changed([](Memory& m) { m.agents[2].berth_extra = 4.5f; }));
    // The stand-off of memory_version 5.
    CHECK(changed([](Memory& m) { m.agents[2].stand_off_id = 102; }));
    CHECK(changed([](Memory& m) { m.agents[2].stand_off_tick = 10; }));
    // The dockings of memory_version 7.
    CHECK(changed([](Memory& m) { m.dock_count = 0; }));
    CHECK(changed([](Memory& m) { m.docks[0].agent = 102; }));
    CHECK(changed([](Memory& m) { m.docks[0].socket = 8; }));
    CHECK(changed([](Memory& m) { m.docks[0].owner = 8; }));
    CHECK(changed([](Memory& m) { m.docks[0].corridor = 8; }));
    CHECK(changed([](Memory& m) { m.docks[0].stage = DockStage::Leaving; }));
    CHECK(changed([](Memory& m) { m.docks[0].front = true; }));
    CHECK(changed([](Memory& m) { m.docks[0].stepped_back = Reason::Stalled; }));
    CHECK(changed([](Memory& m) { m.docks[0].waiting_since = 9; }));
    CHECK(changed([](Memory& m) { m.docks[0].front_since = 9; }));
    CHECK(changed([](Memory& m) { m.docks[0].station = 17.5; }));
    // Of memory_version 8: the turn that is counted, and who counts for the owner's size.
    CHECK(changed([](Memory& m) { m.docks[0].cleared = true; }));
    CHECK(changed([](Memory& m) { m.docks[0].turn_tick = 9; }));
    CHECK(changed([](Memory& m) { m.docks[0].turn_best = 12.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].waiting_direction.y = 1.0; }));
    CHECK(changed([](Memory& m) { m.docks[0].position.x = 5.0; }));
    CHECK(changed([](Memory& m) { m.docks[0].axis.x = 0.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].orientation.w = 0.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].funnel_radius = 0.2; }));
    CHECK(changed([](Memory& m) { m.docks[0].funnel_slope = 0.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].funnel_depth = 0.1; }));
    CHECK(changed([](Memory& m) { m.docks[0].uncertainty = 0.25; }));
    CHECK(changed([](Memory& m) { m.docks[0].approach_speed = 0.25; }));
    CHECK(changed([](Memory& m) { m.docks[0].full_radius = 15.0; }));
    CHECK(changed([](Memory& m) { m.docks[0].owner_position.z = 2.0; }));
    CHECK(changed([](Memory& m) { m.docks[0].owner_velocity.x = 3.0; }));
    CHECK(changed([](Memory& m) { m.docks[0].owner_orientation.w = 0.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].owner_angular_velocity.z = 0.1; }));
    CHECK(changed([](Memory& m) { m.docks[0].coast_acceleration.x = 0.1; }));
    CHECK(changed([](Memory& m) { m.docks[0].retreat_acceleration.y = 1.7; }));
    CHECK(changed([](Memory& m) { m.docks[0].retreat_time = 1.5; }));
    CHECK(changed([](Memory& m) { m.docks[0].bias.x = 0.01; }));
    CHECK(changed([](Memory& m) { m.docks[0].capturing = true; }));
    CHECK(changed([](Memory& m) { m.docks[0].ready = true; }));
    CHECK(changed([](Memory& m) { m.docks[0].capture_since = 9; }));
    // How a moved target is noticed, of memory_version 6.
    CHECK(changed([](Memory& m) { m.agents[2].last_to_target[0] = 1.5f; }));
    CHECK(changed([](Memory& m) { m.agents[2].last_to_target[1] = 1.5f; }));
    CHECK(changed([](Memory& m) { m.agents[2].last_to_target[2] = 1.5f; }));
    CHECK(changed([](Memory& m) { m.agents[2].phase = Phase::Transit; }));
    CHECK(changed([](Memory& m) { m.agents[2].status = Status::Valid; }));
    CHECK(changed([](Memory& m) { m.agents[2].reason = Reason::Detour; }));
    CHECK(changed([](Memory& m) { m.agents[2].side_count = 2; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[0].kind = Entity::Contact; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[0].other = 55; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[0].side = {-1, 0, 0}; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[0].last_needed = 41; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[0].flipped = true; }));
    CHECK(changed([](Memory& m) { m.agents[2].sides[max_side_entries - 1].other = 1; }));
    CHECK(changed([](Memory& m) { m.groups[0].id = 0; }));
    CHECK(changed([](Memory& m) { m.groups[0].revision = 1; }));
    CHECK(changed([](Memory& m) { m.groups[0].ready = true; }));
    CHECK(changed([](Memory& m) { m.groups[1].needs_new_route = true; }));
    CHECK(changed([](Memory& m) { m.groups[1].blocked_since = 9; }));
    CHECK(changed([](Memory& m) { m.groups[1].has_blocked = true; }));

    // Swapping the contents of two entries is a different state.
    auto swapped = MemoryBox(*a);
    std::swap(swapped->agents[0].planned_velocity, swapped->agents[1].planned_velocity);
    CHECK(hash(*swapped) != base);

    // A saved copy hashes like the original.
    const auto copy = MemoryBox(*a);
    CHECK(hash(*copy) == base);
}

TEST_CASE("rebase moves the frame-dependent fields together and nothing else",
          "[foundation][memory]") {
    const auto original = sample_memory();
    auto m = MemoryBox(*original);
    // An entry beyond the count must not be touched.
    m->agents[3].planned_position = {1, 1, 1};

    const FrameShift shift{{100.0, -200.0, 50.0}, {1.5, 0.0, -2.5}, 4};
    rebase(*m, shift);
    CHECK(m->frame_revision == 4);
    for (std::uint32_t i = 0; i < 3; ++i) {
        const AgentMemory& before = original->agents[i];
        const AgentMemory& after = m->agents[i];
        CHECK(after.planned_position == before.planned_position - shift.translation);
        CHECK(after.planned_velocity == before.planned_velocity - shift.velocity);
        CHECK(after.rest_velocity == before.rest_velocity - shift.velocity);
        CHECK(after.intent_velocity == before.intent_velocity - shift.velocity);
        // Relative quantities are unchanged by the shift.
        CHECK(after.planned_velocity - after.rest_velocity ==
              before.planned_velocity - before.rest_velocity);

        // Everything else is as it was.
        AgentMemory restored = after;
        restored.planned_position = before.planned_position;
        restored.planned_velocity = before.planned_velocity;
        restored.rest_velocity = before.rest_velocity;
        restored.intent_velocity = before.intent_velocity;
        CHECK(restored == before);
    }
    CHECK(m->agents[3].planned_position == Vec3{1, 1, 1});
    CHECK(m->docks[0].owner_position == original->docks[0].owner_position - shift.translation);
    CHECK(m->docks[0].owner_velocity == original->docks[0].owner_velocity - shift.velocity);
    DockMemory restored = m->docks[0];
    restored.owner_position = original->docks[0].owner_position;
    restored.owner_velocity = original->docks[0].owner_velocity;
    CHECK(restored == original->docks[0]);
    CHECK(m->tick == original->tick);
    CHECK(m->groups[1] == original->groups[1]);
    CHECK(!(*m == *original));
    CHECK(hash(*m) != hash(*original));

    // Round trip: these values are exactly representable, so the inverse shift restores the
    // state bit for bit.
    rebase(*m, FrameShift{-shift.translation, -shift.velocity, original->frame_revision});
    m->agents[3] = original->agents[3];
    CHECK(*m == *original);
    CHECK(hash(*m) == hash(*original));

    // Two shifts compose like one.
    auto two = MemoryBox(*original);
    auto one = MemoryBox(*original);
    rebase(*two, FrameShift{{8, 0, 0}, {0.5, 0, 0}, 5});
    rebase(*two, FrameShift{{0, 16, 0}, {0, 0.25, 0}, 6});
    rebase(*one, FrameShift{{8, 16, 0}, {0.5, 0.25, 0}, 6});
    CHECK(*two == *one);

    // A zero shift only stamps the revision.
    auto same = MemoryBox(*original);
    rebase(*same, FrameShift{{}, {}, original->frame_revision});
    CHECK(*same == *original);

    // Round trip at a large offset with arbitrary values: equal to rounding (the brief's
    // origin-shift tolerance is 1e-6 m at 1e5 m).
    auto far = MemoryBox(*original);
    far->agents[0].planned_position = {0.1, 0.2, 0.3};
    far->agents[0].planned_velocity = {0.7, -0.3, 0.9};
    const FrameShift big{{1e5 + 0.3, -1e5 + 0.7, 12345.678}, {3.3, -4.4, 5.5}, 9};
    const Vec3 p0 = far->agents[0].planned_position;
    const Vec3 v0 = far->agents[0].planned_velocity;
    rebase(*far, big);
    rebase(*far, FrameShift{-big.translation, -big.velocity, 3});
    CHECK(length(far->agents[0].planned_position - p0) < 1e-10);
    CHECK(length(far->agents[0].planned_velocity - v0) < 1e-14);

    // Rebasing a fresh Memory is harmless.
    MemoryBox fresh;
    rebase(*fresh, shift);
    CHECK(fresh->frame_revision == 4);
    CHECK(fresh->agent_count == 0);
}
