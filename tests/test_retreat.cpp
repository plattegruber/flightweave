// Module "retreat": the certified way out. The certificate against densely sampled truth is in
// retreat_truth.h; here a few hundred of its cases, what the certificate must refuse for reasons
// that are millimetres and that no random case shows, and what the plans look like.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "retreat_truth.h"

namespace {

using namespace flightweave;
using namespace flightweave::detail;
using retreat_truth::Belief;
using retreat_truth::Case;
using retreat_truth::Random;
using retreat_truth::Tally;
using Catch::Approx;

// An owner of 10 m at rest, its socket on the x axis at its surface, a body of 3.3 m whose control
// point is 3.3 m ahead of it. S = 14.3 + the usual gaps.
RetreatQuery still_life() {
    RetreatQuery q;
    q.dt = 0.05;
    q.keep_out = 14.3;
    q.shape.position = {10, 0, 0};
    q.shape.axis = {1, 0, 0};
    q.shape.funnel_radius = 0.2;
    q.shape.funnel_slope = 0.5;
    q.shape.funnel_depth = 0.1;
    q.arm = {-3.3, 0, 0};
    q.position = {13.3, 0, 0};  // docked
    q.brake = 2;
    q.push = 2;
    q.speed_cap = 8;
    q.radius = 3.3;
    return q;
}

// `velocity` for two seconds, and then for good.
Retreat drift(RetreatQuery q) {
    q.coast_time = 2;
    return check_retreat(q, {}, {}, 0, q.velocity, q.brake);
}

bool same(const Retreat& a, const Retreat& b) {
    return a.certified == b.certified && a.margin == b.margin && a.coast == b.coast &&
           a.retreat == b.retreat && a.retreat_time == b.retreat_time &&
           a.path.count == b.path.count &&
           a.path.rest_time == b.path.rest_time && a.path.position == b.path.position;
}

}  // namespace

TEST_CASE("retreat: what is certified holds, whatever was allowed for is done", "[retreat]") {
    Tally tally;
    for (std::uint64_t seed = 0; seed < 600; ++seed) {
        retreat_truth::judge_case(seed, Belief::Honest, 8, tally);
    }
    CHECK(tally.left == 0);
    CHECK(tally.not_outside == 0);
    // It is a test only if it says something: most cases have a way out, and the limit is near.
    CHECK(tally.certified > 250);
    CHECK(tally.nearest < 1e-3);
}

TEST_CASE("retreat: a plain plan holds for every delay up to the declared one", "[retreat]") {
    // It passed for a brake on time and for the latest one, and one in between came 2 mm too near.
    for (const std::uint64_t seed : {8000446ull, 8000449ull, 8002629ull}) {
        Tally tally;
        retreat_truth::judge_case(seed, Belief::Honest, 12, tally);
        CAPTURE(seed, tally.worst);
        CHECK(tally.certified == 1);
        CHECK(tally.left == 0);
    }
}

TEST_CASE("retreat: nothing happens between the instants looked at", "[retreat]") {
    Tally tally;
    for (std::uint64_t seed = 0; seed < 600; ++seed) {
        retreat_truth::judge_calm_case(seed, tally);
    }
    CHECK(tally.left == 0);
    CHECK(tally.not_outside == 0);
    CHECK(tally.flights > 250);
}

TEST_CASE("retreat: a certificate that believes too much is found out", "[retreat]") {
    for (const Belief belief : {Belief::LessUncertainty, Belief::PromptPilot, Belief::NoSpin,
                                Belief::WiderFunnel}) {
        Tally tally;
        for (std::uint64_t seed = 0; seed < 2000; ++seed) {  // the funnel is found out once in 200
            retreat_truth::judge_case(seed, belief, 4, tally);
        }
        CAPTURE(static_cast<int>(belief));
        CHECK(tally.left > 0);
    }
}

TEST_CASE("retreat: a graze between two instants is not outside", "[retreat]") {
    RetreatQuery q = still_life();
    // Past the owner at 10 m/s, far from the funnel, nearest in the middle of the first interval.
    // There it is 2 mm nearer than at its ends.
    q.velocity = {0, 10, 0};
    q.position = {0, -0.25, q.keep_out - 0.001};
    CHECK(length(q.position) > q.keep_out);
    CHECK_FALSE(drift(q).certified);
    q.position.z = q.keep_out + 1e-6;
    const Retreat clear = drift(q);
    CHECK(clear.certified);
    CHECK(clear.margin == infinity);

    // Dips towards the owner and comes back within one interval: 1.25 mm.
    q = still_life();
    q.commit_time = q.dt;
    q.commit = {0, 0, 4};
    q.velocity = {0, 0, -0.1};
    q.position = {0, 0, q.keep_out + 0.0005};
    CHECK_FALSE(check_retreat(q, {}, {}, 0, {}, q.brake).certified);
    q.position.z = q.keep_out + 0.002;
    CHECK(check_retreat(q, {}, {}, 0, {}, q.brake).certified);
}

TEST_CASE("retreat: the funnel has a waist at the socket", "[retreat]") {
    // From behind the socket to before it within one interval, close to the wall: at both ends
    // there is room, at the socket itself there is not.
    RetreatQuery q = still_life();
    q.velocity = {4, 1, 0};
    q.position = {13.2 + 1e-9, 0.19, 0};
    CHECK(funnel_room(q.shape, -0.1, 0.19) >= -1e-12);
    CHECK(funnel_room(q.shape, 0.1, 0.24) > 0);
    CHECK(funnel_room(q.shape, 0.0, 0.215) < 0);
    CHECK_FALSE(drift(q).certified);
    q.position.y = 0.14;
    CHECK(drift(q).certified);
}

TEST_CASE("retreat: the margin is the room that is left", "[retreat]") {
    RetreatQuery q = still_life();
    q.keep_out = 14.0;
    q.tilt = 0.02;  // 0.066 m at the shoe
    q.position = {13.3, 0.1, 0};
    q.velocity = {2, 0, 0};
    // No acceleration and no spin: nothing is lost but the attitude error, and that not at once.
    const Retreat plan = drift(q);
    CHECK(plan.certified);
    // At the start 0.1 is left, beside it and behind it. At depth 0.1, 0.05 s later, the error
    // counts twice: towards the wall, and inward, to where the funnel is narrower.
    CHECK(plan.margin == Approx(0.2 + 0.5 * 0.1 - 0.1 - 0.066 * 1.5).margin(1e-9));

    // A second beginning of the retreat can only take margin away.
    q.uncertainty = 0.05;
    const Retreat prompt = plan_retreat(q);
    q.response = 0.3;
    const Retreat late = check_retreat(q, prompt.coast, prompt.retreat, prompt.retreat_time, {},
                                       q.brake);
    CHECK(late.margin <= prompt.margin);
    CHECK(late.path.rest_time == prompt.path.rest_time);
}

TEST_CASE("retreat: to brake is only the way out of a body that is outside", "[retreat]") {
    RetreatQuery q = still_life();
    q.commit_time = q.dt;
    q.coast_time = 0.15;
    q.uncertainty = 0.01;
    q.dwell = 4;
    q.position = {20, 0, 0};
    q.velocity = {0, 1, 0};
    const Retreat outside = plan_retreat(q);
    CHECK(outside.certified);
    CHECK(outside.margin == infinity);
    CHECK(outside.retreat_time == 0);
    CHECK(outside.coast == Vec3{});

    q = still_life();
    q.commit_time = q.dt;
    q.coast_time = 0.15;
    q.uncertainty = 0.01;
    q.dwell = 4;
    const Retreat docked = plan_retreat(q);
    CHECK(docked.certified);
    CHECK(docked.retreat_time > 0);
    CHECK(docked.margin < infinity);
    CHECK(docked.retreat.x > 1.9);
    const Vec3 rests = state_at(docked.path, docked.path.rest_time).position;
    CHECK(length(rests) > q.keep_out);
}

TEST_CASE("retreat: a plan is what checking it says", "[retreat]") {
    int certified = 0;
    int plain = 0;
    int refused = 0;
    for (std::uint64_t seed = 1000; seed < 1600; ++seed) {
        Random random(seed);
        Case c = retreat_truth::draw(random);
        if (seed % 3 == 0) {
            c.query.brake *= 0.2;  // often too weak
            c.query.push *= 0.2;
        }
        if (seed % 5 == 0) {  // a good way out already
            c.query.position =
                    c.query.position + (c.query.position - c.query.owner.position) * 1.5;
        }
        const RetreatQuery q = c.ask();
        const Retreat plan = plan_retreat(q);
        const Retreat check = check_retreat(q, plan.coast, plan.retreat, plan.retreat_time,
                                            q.owner.velocity, q.brake);
        CAPTURE(seed);
        CHECK(same(plan, check));
        CHECK(plan.certified == (plan.margin >= 0));
        // retreat_time 0 is the plain plan, which was outside throughout, and nothing else
        // (dock.h, keep_docks). A plan with a retreat may be outside throughout as well.
        CHECK((plan.retreat_time > 0 || plan.margin == infinity));
        CHECK(plan.path.count <= max_path_segments);
        CHECK(length(plan.coast) <= q.push * (1 + 1e-9));
        CHECK(length(plan.retreat) <= q.push * (1 + 1e-9));
        certified += plan.certified;
        plain += plan.retreat_time == 0;
        refused += !plan.certified;
        CHECK(same(plan, plan_retreat(q)));
    }
    CHECK(certified > 200);
    CHECK(plain > 10);
    CHECK(refused > 50);
}

TEST_CASE("retreat: nonsense is not certified", "[retreat]") {
    RetreatQuery q = still_life();
    q.position.x = std::nan("");
    CHECK_FALSE(plan_retreat(q).certified);
    q = still_life();
    q.velocity = {1e-3, 0, 0};
    q.brake = 1e-6;  // would take longer than the certificate looks
    CHECK_FALSE(plan_retreat(q).certified);
    q = still_life();
    q.position = {0, 0, 0};
    CHECK_FALSE(plan_retreat(q).certified);
}
