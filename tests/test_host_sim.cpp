// The reference host end to end: simulator, coordinator seam, acceptance evaluation, traces,
// render-rate independence and save / restore.
//
// Every run here uses the stand-in coordinator (or a small fake) and the host's own reading
// of an order, so that what is under test is the host and not the library. The library
// behind the same seam is exercised by tests/test_step.cpp and the school example.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "flightweave_host/trace.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::length;

namespace {

AgentSpec flyer(Id id, Vec3 start, Vec3 finish) {
    AgentSpec a;
    a.id = id;
    a.start = start;
    a.finish = finish;
    a.radius = 3.3;
    a.ability.max_speed = 14.0;
    a.ability.max_acceleration = 2.0;
    a.ability.max_braking = 2.0;
    a.deadline = 60.0;
    return a;
}

// Two agents on parallel lanes 40 m apart: nothing to avoid.
Scenario two_lanes() {
    Scenario s;
    s.name = "two lanes";
    s.seed = 7;
    s.max_duration = 60.0;
    s.agents = {flyer(11, {0, 0, 0}, {0, 120, 0}), flyer(12, {40, 0, 0}, {40, 100, 5})};
    return s;
}

SimOptions host_only() {
    SimOptions options;
    options.reference = reference_model;
    return options;
}

Scenario school() {
    LoadResult loaded = load_scenario(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/school.json");
    REQUIRE(loaded.ok);
    return loaded.scenario;
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> lines;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    return lines;
}

std::vector<std::string> cells_of(const std::string& line) {
    std::vector<std::string> cells;
    std::string cell;
    std::istringstream in(line);
    while (std::getline(in, cell, ',')) cells.push_back(cell);
    if (!line.empty() && line.back() == ',') cells.emplace_back();
    return cells;
}

// Wraps a coordinator and remembers what each snapshot held.
class Spy final : public Coordinator {
public:
    struct Seen {
        flightweave::Tick tick = 0;
        std::size_t contacts = 0;
        bool intruder = false;
        Vec3 intruder_position{};
        std::vector<flightweave::Agent> agents;
    };
    explicit Spy(Coordinator& inner) : inner_(&inner) {}
    const char* name() const override { return "spy"; }
    TickOutput step(const flightweave::Snapshot& world) override {
        Seen seen;
        seen.tick = world.clock.tick;
        seen.contacts = world.contacts.size();
        for (const flightweave::Contact& c : world.contacts) {
            if (c.kind == flightweave::ContactKind::Traffic) {
                seen.intruder = true;
                seen.intruder_position = c.position;
            }
        }
        seen.agents.assign(world.agents.begin(), world.agents.end());
        history.push_back(std::move(seen));
        return inner_->step(world);
    }
    std::vector<std::byte> save() const override { return inner_->save(); }
    bool restore(std::span<const std::byte> state) override { return inner_->restore(state); }
    std::uint64_t state_hash() const override { return inner_->state_hash(); }

    std::vector<Seen> history;

private:
    Coordinator* inner_;
};

// Commits normally for a while, then rejects every tick, as flightweave::step does for a
// bad snapshot.
class GoesQuiet final : public Coordinator {
public:
    explicit GoesQuiet(flightweave::Tick last) : last_(last) {}
    const char* name() const override { return "goes quiet"; }
    TickOutput step(const flightweave::Snapshot& world) override {
        if (world.clock.tick > last_) {
            TickOutput out;
            out.result.status = flightweave::TickStatus::InvalidInput;
            out.result.problem = flightweave::Problem::SnapshotStale;
            return out;
        }
        return inner_.step(world);
    }
    std::vector<std::byte> save() const override { return {}; }
    bool restore(std::span<const std::byte>) override { return true; }
    std::uint64_t state_hash() const override { return 0; }

private:
    StandinCoordinator inner_;
    flightweave::Tick last_;
};

// Reports what the library would in the unavoidable case: a conflict, with a bounded order.
class ReportsConflict final : public Coordinator {
public:
    const char* name() const override { return "reports conflict"; }
    TickOutput step(const flightweave::Snapshot& world) override {
        orders_.clear();
        for (const flightweave::Agent& a : world.agents) {
            flightweave::Guidance g;
            g.id = a.id;
            g.kind = flightweave::OrderKind::Stop;
            g.status = flightweave::Status::UnavoidableConflict;
            g.reason = flightweave::Reason::InvariantLost;
            g.host_assist = true;
            g.velocity = a.velocity;
            g.fallback_brake = 1.7;
            g.acceleration_cap = 1.8;
            g.issued_tick = world.clock.tick;
            g.valid_until_tick = world.clock.tick + 2;
            g.time_to_violation = 0.15;
            orders_.push_back(g);
        }
        TickOutput out;
        out.committed = true;
        out.result.committed = true;
        out.result.status = flightweave::TickStatus::Degraded;
        out.orders = orders_;
        return out;
    }
    std::vector<std::byte> save() const override { return {}; }
    bool restore(std::span<const std::byte>) override { return true; }
    std::uint64_t state_hash() const override { return 0; }

private:
    std::vector<flightweave::Guidance> orders_;
};

// The stand-in's orders, with a Memory hash the test chooses: what a coordinator whose Memory
// alone differs looks like to the host.
class ClaimsMemory final : public Coordinator {
public:
    explicit ClaimsMemory(std::uint64_t hash) : hash_(hash) {}
    const char* name() const override { return "claims memory"; }
    TickOutput step(const flightweave::Snapshot& world) override { return inner_.step(world); }
    std::vector<std::byte> save() const override { return inner_.save(); }
    bool restore(std::span<const std::byte> state) override { return inner_.restore(state); }
    std::uint64_t state_hash() const override { return hash_; }
    void set(std::uint64_t hash) { hash_ = hash; }

private:
    StandinCoordinator inner_;
    std::uint64_t hash_;
};

}  // namespace

TEST_CASE("host sim: two agents on clear lanes reach and hold their finishes", "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    REQUIRE(sim.valid());
    CHECK(sim.physics_dt() == Approx(1.0 / 60.0));
    CHECK(sim.coordination_dt() == Approx(0.05));
    sim.run();
    REQUIRE(sim.finished());
    CHECK_FALSE(sim.step());  // finished: nothing more happens

    const Recording& rec = sim.recording();
    REQUIRE(rec.frames.size() == sim.physics_tick() + 1);
    CHECK(rec.frames.front().tick == 0u);
    CHECK(rec.frames.back().time == Approx(sim.time()));
    // One coordination tick per three physics ticks, starting at tick 0.
    for (std::size_t k = 0; k < rec.coordination.size(); ++k) {
        CHECK(rec.coordination[k].physics_tick == 3 * k);
        CHECK(rec.coordination[k].tick == k);
        CHECK(rec.coordination[k].committed);
    }
    CHECK(rec.coordination.size() == (sim.physics_tick() + 2) / 3);

    const ClearanceReport clearance = check_clearance(s, rec);
    const Summary summary = evaluate(s, rec, clearance);
    INFO(format_summary(summary, true));
    CHECK(summary.passed());
    CHECK(summary.controlled == 2u);
    CHECK(summary.arrived == 2u);
    CHECK(summary.rejected_ticks == 0u);
    CHECK(summary.seed == 7u);
    // The run stopped because both had completed their hold, well before the deadline.
    CHECK(summary.run_time < 45.0);
    CHECK(summary.arrival_time == Approx(summary.run_time));
    // Inside the acceptance limits with the planning margins to spare.
    CHECK(summary.peak_speed <= 0.95 * 14.0 + 1e-9);
    CHECK(summary.peak_acceleration <= 0.90 * 2.0 + 1e-6);
    CHECK(summary.peak_speed > 8.0);
    CHECK(summary.saturation_ticks == 0u);
    // Lanes 40 m apart: 40 - 6.6 at the start is as close as they get.
    CHECK(summary.min_gap.gap == Approx(40.0 - 6.6).margin(1e-6));
    CHECK(summary.min_gap.first == 11u);
    CHECK(summary.min_gap.other == 12u);
    CHECK(summary.status_counts[static_cast<std::size_t>(flightweave::Status::Valid)] ==
          2 * rec.coordination.size());

    for (std::size_t i = 0; i < 2; ++i) {
        const AgentOutcome& a = summary.agents[i];
        INFO("agent " << a.id);
        CHECK(a.arrived);
        CHECK(a.arrival_time <= s.agents[i].deadline);
        CHECK(a.final_distance <= s.finish.position_tolerance);
        CHECK(a.final_speed < s.finish.speed_tolerance);
        // Straight line: the path is as long as the leg, to within the final tolerance.
        CHECK(a.path_length == Approx(length(s.agents[i].finish - s.agents[i].start)).margin(1.0));
        // Held for the SAME final two seconds: inside the tolerances at every frame of them.
        const std::size_t frames = rec.frames.size();
        for (std::size_t f = frames - 121; f < frames; ++f) {
            const AgentSample& sample = rec.frames[f].agents[i];
            CHECK(length(sample.position - s.agents[i].finish) <= 1.0);
            CHECK(length(sample.velocity) < 0.15);
        }
    }
    // The far agent arrives last and fixes the end of the run.
    CHECK(summary.agents[0].arrival_time > summary.agents[1].arrival_time);

    const std::string text = format_summary(summary);
    CHECK(text.find("PASS") != std::string::npos);
    CHECK(text.find("arrived         2 of 2") != std::string::npos);
    const std::string json = summary_json(summary);
    CHECK(json.find("\"passed\": true") != std::string::npos);
    CHECK(json.find("\"arrived\": 2") != std::string::npos);
}

TEST_CASE("host sim: physics is 60 Hz point-mass integration of the pilot's acceleration",
          "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    sim.run_until(10.0);
    CHECK(sim.physics_tick() == 600u);
    CHECK(sim.time() == Approx(10.0));
    const Recording& rec = sim.recording();
    const double h = 1.0 / 60.0;
    for (std::size_t f = 1; f < rec.frames.size(); ++f) {
        for (std::size_t i = 0; i < 2; ++i) {
            const AgentSample& a = rec.frames[f - 1].agents[i];
            const AgentSample& b = rec.frames[f].agents[i];
            // No velocity write: velocity and position change by the reported acceleration.
            REQUIRE(length(b.velocity - a.velocity - b.acceleration * h) < 1e-12);
            REQUIRE(length(b.position - a.position - a.velocity * h -
                           b.acceleration * (h * h / 2)) < 1e-12);
            REQUIRE(length(b.acceleration) <= 1.8 + 1e-9);
        }
    }
    // Orders change only at coordination ticks: the acceleration is constant across the
    // three physics steps of a commit while the agent is still speeding up.
    CHECK(rec.frames[4].agents[0].acceleration == rec.frames[6].agents[0].acceleration);
    CHECK(length(rec.frames[4].agents[0].acceleration) == Approx(1.8));
}

TEST_CASE("host sim: rates that do not divide are refused", "[host][sim]") {
    Scenario s = two_lanes();
    StandinCoordinator coordinator;
    SimOptions options = host_only();
    options.physics_hz = 60;
    options.coordination_hz = 25;
    Simulator sim(s, coordinator, options);
    CHECK_FALSE(sim.valid());
    CHECK_FALSE(sim.error().empty());
    CHECK_FALSE(sim.step());

    options.physics_hz = 120;
    options.coordination_hz = 20;
    Simulator finer(s, coordinator, options);
    REQUIRE(finer.valid());
    CHECK(finer.physics_dt() == Approx(1.0 / 120.0));
    finer.run();
    const Summary summary = evaluate(s, finer.recording(), check_clearance(s, finer.recording()));
    CHECK(summary.passed());
    CHECK(summary.physics_hz == 120);
}

TEST_CASE("host sim: results do not depend on the render rate", "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator plain_coordinator;
    Simulator plain(s, plain_coordinator, host_only());
    plain.run();
    const Recording& reference = plain.recording();

    for (const int render_hz : {24, 60, 144}) {
        INFO("render rate " << render_hz << " Hz");
        StandinCoordinator coordinator;
        Simulator sim(s, coordinator, host_only());
        std::uint64_t callbacks = 0;
        double worst_alpha = 0;
        const RenderLoopStats stats = run_render_loop(sim, render_hz, [&](const Simulator&, double alpha) {
            ++callbacks;
            worst_alpha = std::max(worst_alpha, alpha);
        });
        REQUIRE(sim.finished());
        CHECK(callbacks == stats.frames);
        CHECK(worst_alpha < 1.0);
        CHECK(stats.physics_steps == plain.physics_tick());
        // 24 Hz renders 2.5 physics steps per frame, 144 Hz one every 2.4 frames.
        if (render_hz == 24) CHECK(stats.most_steps_in_a_frame == 3u);
        if (render_hz == 60) CHECK(stats.most_steps_in_a_frame == 1u);
        if (render_hz == 144) {
            CHECK(stats.most_steps_in_a_frame == 1u);
            CHECK(stats.frames > 2 * stats.physics_steps);
        }
        // Same ticks, same states, same orders, bit for bit.
        REQUIRE(sim.recording().frames.size() == reference.frames.size());
        const Divergence d = first_divergence(reference, sim.recording());
        CHECK_FALSE(d.diverged);
        CHECK(d.compared == reference.frames.size());
        CHECK(sim.state_hash() == plain.state_hash());
        REQUIRE(sim.recording().coordination.size() == reference.coordination.size());
        for (std::size_t k = 0; k < reference.coordination.size(); ++k) {
            REQUIRE(sim.recording().coordination[k].command_hash ==
                    reference.coordination[k].command_hash);
        }
        CHECK(sim.recording().frames.back().agents[0].position ==
              reference.frames.back().agents[0].position);
    }
}

TEST_CASE("host sim: state hashes tell different runs apart", "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator a_coordinator;
    Simulator a(s, a_coordinator, host_only());
    a.run();
    Scenario nudged = s;
    nudged.agents[1].finish.z += 1e-9;
    StandinCoordinator b_coordinator;
    Simulator b(nudged, b_coordinator, host_only());
    b.run();
    const Divergence d = first_divergence(a.recording(), b.recording());
    CHECK(d.diverged);
    // The start is identical; the first differing order is issued at tick 0 and has moved
    // the bodies apart one physics step later.
    CHECK(d.tick == 1u);
}

TEST_CASE("host sim: the state hash covers the coordinator's Memory", "[host][sim]") {
    // Every determinism statement of the acceptance run compares this hash. Bodies and
    // orders in force are not the whole state: a coordinator whose Memory differs while its
    // orders so far agree is a different state, and the hash has to say so.
    const Scenario s = two_lanes();
    ClaimsMemory same_coordinator(0x1234u);
    ClaimsMemory a_coordinator(0x1234u);
    ClaimsMemory b_coordinator(0x1235u);
    Simulator same(s, same_coordinator, host_only());
    Simulator a(s, a_coordinator, host_only());
    Simulator b(s, b_coordinator, host_only());
    same.run();
    a.run();
    b.run();

    // Same orders, same bodies, in every frame.
    REQUIRE(a.recording().frames.size() == b.recording().frames.size());
    REQUIRE(a.recording().frames.size() > 1);
    for (std::size_t f = 0; f < a.recording().frames.size(); ++f) {
        const Frame& fa = a.recording().frames[f];
        const Frame& fb = b.recording().frames[f];
        REQUIRE(fa.agents.size() == fb.agents.size());
        for (std::size_t i = 0; i < fa.agents.size(); ++i) {
            REQUIRE(fa.agents[i].position == fb.agents[i].position);
            REQUIRE(fa.agents[i].velocity == fb.agents[i].velocity);
        }
    }

    CHECK(a.state_hash() == same.state_hash());
    CHECK(a.state_hash() != b.state_hash());
    CHECK_FALSE(first_divergence(a.recording(), same.recording()).diverged);
    // The Memory differs from the first frame on, and that is where the divergence is found.
    const Divergence d = first_divergence(a.recording(), b.recording());
    CHECK(d.diverged);
    CHECK(d.tick == 0u);

    // A Memory that changes at a later tick, with nothing else changing, shows from there.
    ClaimsMemory late_coordinator(0x1234u);
    Simulator late(s, late_coordinator, host_only());
    for (int i = 0; i < 40; ++i) REQUIRE(late.step());
    late_coordinator.set(0x9999u);
    late.run();
    const Divergence later = first_divergence(a.recording(), late.recording());
    CHECK(later.diverged);
    CHECK(later.tick > 0u);
    CHECK(later.tick <= 41u);
}

TEST_CASE("host sim: save, restore and replay give identical hashes", "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator first_coordinator;
    Simulator original(s, first_coordinator, host_only());
    original.run_until(12.0);
    REQUIRE(original.physics_tick() == 720u);
    const Checkpoint checkpoint = original.save();
    original.run();

    StandinCoordinator second_coordinator;
    Simulator restored(s, second_coordinator, host_only());
    REQUIRE(restored.restore(checkpoint));
    CHECK(restored.physics_tick() == 720u);
    CHECK(restored.time() == Approx(12.0));
    CHECK_FALSE(restored.finished());
    restored.run();

    CHECK(restored.physics_tick() == original.physics_tick());
    CHECK(restored.recording().frames.front().tick == 720u);
    const Divergence d = first_divergence(original.recording(), restored.recording());
    CHECK_FALSE(d.diverged);
    CHECK(d.compared == original.physics_tick() - 720 + 1);
    CHECK(restored.state_hash() == original.state_hash());
    // The restored part alone still shows both arrivals.
    const Summary tail = evaluate(s, restored.recording(), check_clearance(s, restored.recording()));
    CHECK(tail.arrived == 2u);

    // Restoring twice from the same checkpoint works, and so does restoring into the
    // simulator the checkpoint came from.
    REQUIRE(original.restore(checkpoint));
    original.run();
    CHECK(original.state_hash() == restored.state_hash());

    // A checkpoint of another scenario is refused.
    Scenario other = s;
    other.agents.pop_back();
    StandinCoordinator third_coordinator;
    Simulator mismatched(other, third_coordinator, host_only());
    CHECK_FALSE(mismatched.restore(checkpoint));
}

TEST_CASE("host sim: shuffled snapshot arrays change nothing", "[host][sim]") {
    const Scenario s = two_lanes();
    StandinCoordinator a_coordinator;
    Simulator a(s, a_coordinator, host_only());
    a.run();
    SimOptions options = host_only();
    options.snapshot.shuffle_seed = 12345;
    StandinCoordinator b_coordinator;
    Simulator b(s, b_coordinator, options);
    b.run();
    CHECK_FALSE(first_divergence(a.recording(), b.recording()).diverged);
    CHECK(a.state_hash() == b.state_hash());
}

TEST_CASE("host sim: the trace, and a filtered trace, change no outcome", "[host][sim][trace]") {
    const Scenario s = two_lanes();
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    sim.run();
    const Recording& rec = sim.recording();
    const std::uint64_t hash_before = sim.state_hash();
    const ClearanceReport clearance = check_clearance(s, rec);
    const Summary before = evaluate(s, rec, clearance);

    std::ostringstream full;
    const TraceStats full_stats = write_trace(full, s, rec, clearance);
    std::ostringstream filtered;
    TraceOptions only;
    only.only_agent = 12;
    const TraceStats filtered_stats = write_trace(filtered, s, rec, clearance, only);

    // Writing traces touched nothing.
    CHECK(sim.state_hash() == hash_before);
    const Summary after = evaluate(s, sim.recording(), check_clearance(s, sim.recording()));
    CHECK(after.final_state_hash == before.final_state_hash);
    CHECK(after.min_gap.gap == before.min_gap.gap);
    CHECK(after.arrival_time == before.arrival_time);

    // A second, identical run traced with the filter from the start is the same run.
    StandinCoordinator again_coordinator;
    Simulator again(s, again_coordinator, host_only());
    again.run();
    std::ostringstream again_filtered;
    write_trace(again_filtered, s, again.recording(), check_clearance(s, again.recording()), only);
    CHECK(again.state_hash() == hash_before);
    CHECK(again_filtered.str() == filtered.str());

    const std::vector<std::string> all = lines_of(full.str());
    const std::vector<std::string> some = lines_of(filtered.str());
    REQUIRE(all.size() == full_stats.rows + 1);
    REQUIRE(some.size() == filtered_stats.rows + 1);
    CHECK(full_stats.agent_rows == 2 * rec.frames.size());
    CHECK(filtered_stats.agent_rows == rec.frames.size());
    CHECK(all[0] == trace_header());
    CHECK(some[0] == trace_header());
    const std::size_t columns = cells_of(all[0]).size();
    CHECK(columns == 31);

    // The filtered trace is exactly the full trace's rows for that agent.
    std::vector<std::string> expected;
    for (std::size_t i = 1; i < all.size(); ++i) {
        const std::vector<std::string> cells = cells_of(all[i]);
        REQUIRE(cells.size() == columns);
        if (cells[2] == "agent" && cells[3] == "12") expected.push_back(all[i]);
    }
    REQUIRE(some.size() == expected.size() + 1);
    for (std::size_t i = 0; i < expected.size(); ++i) REQUIRE(some[i + 1] == expected[i]);

    // Spot-check one row against the recording: tick 300, agent 11.
    std::map<std::string, std::size_t> column;
    const std::vector<std::string> names = cells_of(all[0]);
    for (std::size_t i = 0; i < names.size(); ++i) column[names[i]] = i;
    bool found = false;
    for (std::size_t i = 1; i < all.size(); ++i) {
        const std::vector<std::string> cells = cells_of(all[i]);
        if (cells[column["tick"]] != "300" || cells[column["id"]] != "11") continue;
        found = true;
        const AgentSample& sample = rec.frames[300].agents[0];
        CHECK(std::stod(cells[column["time"]]) == Approx(5.0));
        CHECK(cells[column["kind"]] == "agent");
        CHECK(cells[column["group"]].empty());
        CHECK(std::stod(cells[column["y"]]) == Approx(sample.position.y).margin(1e-6));
        CHECK(std::stod(cells[column["vy"]]) == Approx(sample.velocity.y).margin(1e-6));
        CHECK(std::stod(cells[column["ref_vy"]]) == Approx(sample.velocity.y).margin(1e-6));
        CHECK(std::stod(cells[column["ay"]]) == Approx(sample.acceleration.y).margin(1e-6));
        CHECK(cells[column["order"]] == "velocity");
        CHECK(cells[column["status"]] == "valid");
        CHECK(cells[column["phase"]] == "transit");
        CHECK(std::stod(cells[column["closest_gap"]]) == Approx(clearance.nearest[300][0].gap).margin(1e-6));
        CHECK(cells[column["closest_kind"]] == "agent");
        CHECK(cells[column["closest_id"]] == "12");
        CHECK(cells[column["saturated"]] == "0");
        CHECK(std::stod(cells[column["radius"]]) == Approx(3.3));
        CHECK(std::stod(cells[column["finish_y"]]) == Approx(120.0));
    }
    CHECK(found);

    // Thinned traces keep the first and the last tick.
    TraceOptions thin;
    thin.every = 60;
    std::ostringstream thinned;
    write_trace(thinned, s, rec, clearance, thin);
    const std::vector<std::string> few = lines_of(thinned.str());
    CHECK(few.size() < all.size() / 30);
    CHECK(cells_of(few[1])[0] == "0");
    CHECK(cells_of(few.back())[0] == std::to_string(rec.frames.back().tick));
}

TEST_CASE("host sim: trace rows for obstacles, the intruder and groups", "[host][sim][trace]") {
    Scenario s = with_crossing(school(), true);
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    sim.run_until(23.0);
    const Recording& rec = sim.recording();
    const ClearanceReport clearance = check_clearance(s, rec);
    std::ostringstream out;
    TraceOptions options;
    options.only_agent = 107;
    options.every = 3;
    write_trace(out, s, rec, clearance, options);
    const std::vector<std::string> lines = lines_of(out.str());
    std::size_t obstacles = 0;
    std::size_t intruders = 0;
    std::size_t agents = 0;
    for (std::size_t i = 1; i < lines.size(); ++i) {
        const std::vector<std::string> cells = cells_of(lines[i]);
        REQUIRE(cells.size() == 31);
        if (cells[2] == "obstacle") {
            ++obstacles;
            CHECK(cells[3] == "901");
            CHECK(std::stod(cells[27]) == Approx(42.0));
        } else if (cells[2] == "intruder") {
            ++intruders;
            CHECK(cells[3] == "902");
            CHECK(std::stod(cells[1]) >= 22.0 - 1e-9);  // never before it appeared
            CHECK(std::stod(cells[7]) == Approx(370.0));
        } else {
            ++agents;
            CHECK(cells[3] == "107");
            CHECK(cells[4] == "1");  // its group
        }
    }
    CHECK(obstacles == 1);
    CHECK(intruders == 21);  // t = 22.00, 22.05, ..., 23.00
    CHECK(agents == 461);
}

TEST_CASE("host sim: the snapshot never holds the future", "[host][sim]") {
    const Scenario s = with_crossing(school(), true);
    StandinCoordinator inner;
    Spy spy(inner);
    Simulator sim(s, spy, host_only());
    sim.run_until(24.0);
    REQUIRE(spy.history.size() >= 480);
    for (const Spy::Seen& seen : spy.history) {
        INFO("coordination tick " << seen.tick);
        const double time = static_cast<double>(seen.tick) * 0.05;
        if (seen.tick < 440) {
            // The intruder appears at t = 22 s, tick 440. Before that the library is told
            // nothing about it.
            REQUIRE_FALSE(seen.intruder);
            REQUIRE(seen.contacts == 1);
        } else {
            REQUIRE(seen.intruder);
            REQUIRE(seen.contacts == 2);
            REQUIRE(seen.intruder_position.x == Approx(-80.0 + 10.0 * (time - 22.0)).margin(1e-9));
            REQUIRE(seen.intruder_position.y == 370.0);
        }
        REQUIRE(seen.agents.size() == 30);
    }
    // What the snapshot says about an agent is its realised state at that instant.
    const Recording& rec = sim.recording();
    const Spy::Seen& sample = spy.history[200];
    const Frame& frame = rec.frames[600];
    for (const flightweave::Agent& a : sample.agents) {
        const std::size_t i = find_agent(s, a.id);
        CHECK(a.position == frame.agents[i].position);
        CHECK(a.velocity == frame.agents[i].velocity);
        // Feedback: achieved acceleration over the last period, as realised.
        REQUIRE(a.feedback.has_achieved_acceleration);
        const Vec3 achieved =
            (frame.agents[i].velocity - rec.frames[597].agents[i].velocity) * 20.0;
        CHECK(length(a.feedback.achieved_acceleration - achieved) < 1e-9);
        CHECK(a.feedback.status == flightweave::PilotStatus::Tracking);
    }
    CHECK(spy.history[0].agents[0].feedback.status == flightweave::PilotStatus::Unknown);
}

TEST_CASE("host sim: the checker catches what the stand-in flies into", "[host][sim]") {
    // No avoidance: the two centre lanes of the school pass 6 m from the obstacle's centre.
    const Scenario s = school();
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    sim.run();
    const ClearanceReport clearance = check_clearance(s, sim.recording());
    const Summary summary = evaluate(s, sim.recording(), clearance);
    CHECK_FALSE(summary.passed());
    CHECK(summary.arrived == 30u);  // they all get there, through the obstacle
    CHECK(clearance.agent_obstacle.gap == Approx(6.0 - 42.0 - 3.3).margin(1e-3));
    CHECK(clearance.agent_obstacle.other == 901u);
    // The school flies in formation, so agents keep their 12 m grid: 5.4 m of surface gap.
    CHECK(clearance.agent_agent.gap == Approx(12.0 - 6.6).margin(0.05));
    bool clearance_failure = false;
    for (const Failure& f : summary.failures) {
        CHECK(f.check == "clearance");
        if (f.check == "clearance") clearance_failure = true;
    }
    CHECK(clearance_failure);
    CHECK(format_summary(summary).find("FAIL") != std::string::npos);
    CHECK(summary.peak_speed <= 14.0);
    CHECK(summary.peak_acceleration <= 2.0);

    // Head-on with no avoidance: they meet in the middle.
    const Scenario pair = head_on_pair();
    StandinCoordinator pair_coordinator;
    Simulator pair_sim(pair, pair_coordinator, host_only());
    pair_sim.run();
    const ClearanceReport pair_clearance = check_clearance(pair, pair_sim.recording());
    CHECK(pair_clearance.overall.gap == Approx(-6.6).margin(1e-6));
    CHECK(pair_clearance.overall.first == 1u);
    CHECK(pair_clearance.overall.other == 2u);
    // Exact mirror symmetry of the two realised paths.
    for (const Frame& f : pair_sim.recording().frames) {
        REQUIRE(f.agents[0].position.x == -f.agents[1].position.x);
        REQUIRE(f.agents[0].velocity.x == -f.agents[1].velocity.x);
    }
    // The ballistic body is never steered and never expected to arrive.
    const Scenario ballistic = head_on_ballistic();
    StandinCoordinator ballistic_coordinator;
    Simulator ballistic_sim(ballistic, ballistic_coordinator, host_only());
    ballistic_sim.run();
    const Recording& rec = ballistic_sim.recording();
    CHECK(rec.frames.back().agents[1].velocity == Vec3{-8, 0, 0});
    CHECK(rec.frames.back().agents[1].position.x == Approx(80.0 - 8.0 * rec.frames.back().time));
    const Summary ballistic_summary =
        evaluate(ballistic, rec, check_clearance(ballistic, rec));
    CHECK(ballistic_summary.controlled == 1u);
    CHECK(ballistic_summary.arrived == 1u);
    CHECK(rec.coordination[0].orders[1].kind == flightweave::OrderKind::None);
}

TEST_CASE("host sim: when coordination stops, orders expire into a stop", "[host][sim]") {
    const Scenario s = two_lanes();
    GoesQuiet coordinator(100);  // commits ticks 0..100 (5 s), then rejects everything
    Simulator sim(s, coordinator, host_only());
    sim.run_until(20.0);
    const Recording& rec = sim.recording();
    // At 5 s the agents are doing 9 m/s (1.8 m/s^2 for 5 s).
    CHECK(length(rec.frames[303].agents[0].velocity) == Approx(9.09).margin(1e-6));
    // The last order (tick 100, t = 5 s) is valid for two periods; then the pilot brakes at
    // the order's fallback rate without being told to.
    CHECK(length(rec.frames[306].agents[0].velocity) == Approx(9.09).margin(1e-6));
    const double speed_later = length(rec.frames[306 + 60].agents[0].velocity);
    CHECK(speed_later == Approx(9.09 - 1.7).margin(1e-6));
    CHECK(length(rec.frames.back().agents[0].velocity) == Approx(0.0).margin(1e-9));
    CHECK(length(rec.frames.back().agents[1].velocity) == Approx(0.0).margin(1e-9));

    const Summary summary = evaluate(s, rec, check_clearance(s, rec));
    CHECK(summary.rejected_ticks == rec.coordination.size() - 101);
    CHECK(summary.peak_acceleration <= 1.8 + 1e-6);
    REQUIRE_FALSE(summary.notes.empty());
    CHECK(summary.notes[0].find("rejected") != std::string::npos);
    CHECK(rec.coordination[150].problem == flightweave::Problem::SnapshotStale);
    CHECK_FALSE(rec.coordination[150].committed);
    // The order in force is still on record, marked as not fresh.
    CHECK(rec.coordination[150].orders[0].present);
    CHECK_FALSE(rec.coordination[150].orders[0].fresh);
}

TEST_CASE("host acceptance: each assertion fails when it should", "[host][acceptance]") {
    const Scenario s = two_lanes();
    StandinCoordinator coordinator;
    Simulator sim(s, coordinator, host_only());
    sim.run();
    const Recording good = sim.recording();
    REQUIRE(evaluate(s, good, check_clearance(s, good)).passed());

    const auto failed = [&](const Scenario& scenario, const Recording& rec, const char* check) {
        const Summary summary = evaluate(scenario, rec, check_clearance(scenario, rec));
        for (const Failure& f : summary.failures) {
            if (f.check == check) return true;
        }
        return false;
    };

    SECTION("deadline") {
        Scenario strict = s;
        strict.agents[0].deadline = 10.0;
        CHECK(failed(strict, good, "arrival"));
        const Summary summary = evaluate(strict, good, check_clearance(strict, good));
        CHECK(summary.arrived == 1u);
    }
    // The run ends when the last agent has held for the two seconds; the other one was
    // there earlier. `late` is the one whose hold ends with the recording.
    const Summary whole = evaluate(s, good, check_clearance(s, good));
    REQUIRE(whole.arrived == 2u);
    REQUIRE(s.finish.hold == 2.0);
    const std::size_t late = whole.agents[0].arrival_time > whole.agents[1].arrival_time ? 0 : 1;
    REQUIRE(whole.agents[late].arrival_time == Approx(good.frames.back().time).margin(1e-9));
    REQUIRE(whole.agents[1 - late].arrival_time < good.frames.back().time - 1.0);

    SECTION("not there at the end") {
        // 3.3 s short: the recording ends before the late agent is inside the tolerances at
        // all. This says nothing about the length of the hold; the next two sections do.
        Recording cut = good;
        cut.frames.resize(cut.frames.size() - 200);
        const Summary summary = evaluate(s, cut, check_clearance(s, cut));
        CHECK(failed(s, cut, "arrival"));
        const AgentOutcome& a = summary.agents[late];
        CHECK_FALSE(a.arrived);
        CHECK((a.final_distance > s.finish.position_tolerance ||
               a.final_speed >= s.finish.speed_tolerance));
    }
    SECTION("there, but not for the whole hold") {
        // The brief asks for "the same final two seconds". One second short of the end the
        // late agent is inside both tolerances and has been for a second: not arrived.
        Recording cut = good;
        cut.frames.resize(cut.frames.size() - 60);
        const Summary summary = evaluate(s, cut, check_clearance(s, cut));
        CHECK(failed(s, cut, "arrival"));
        const AgentOutcome& a = summary.agents[late];
        CHECK_FALSE(a.arrived);
        CHECK(a.final_distance <= s.finish.position_tolerance);
        CHECK(a.final_speed < s.finish.speed_tolerance);
        // The other one had held its two seconds by then and still counts.
        CHECK(summary.agents[1 - late].arrived);
        CHECK(summary.arrived == 1u);
    }
    SECTION("the hold is counted to the tick") {
        // One frame less than the two seconds is not the two seconds.
        Recording cut = good;
        cut.frames.pop_back();
        const Summary summary = evaluate(s, cut, check_clearance(s, cut));
        CHECK(failed(s, cut, "arrival"));
        CHECK_FALSE(summary.agents[late].arrived);
        CHECK(summary.agents[1 - late].arrived);
        // And arrival is when the hold was complete, not when the agent came inside.
        CHECK(summary.agents[1 - late].arrival_time ==
              Approx(whole.agents[1 - late].arrival_time).margin(1e-9));
    }
    SECTION("drifting off during the final hold") {
        Recording drift = good;
        drift.frames.back().agents[1].velocity = {0.2, 0, 0};
        CHECK(failed(s, drift, "arrival"));
    }
    SECTION("teleport") {
        Recording jump = good;
        for (std::size_t f = 400; f < jump.frames.size(); ++f) {
            jump.frames[f].agents[0].position.x += 3.0;
        }
        CHECK(failed(s, jump, "continuity"));
    }
    SECTION("velocity reset") {
        Recording reset = good;
        for (std::size_t f = 400; f < reset.frames.size(); ++f) {
            reset.frames[f].agents[0].velocity.x += 0.5;  // 30 m/s^2 in one step
        }
        CHECK(failed(s, reset, "limits"));
    }
    SECTION("skipped agent") {
        Recording skipped = good;
        skipped.frames[500].agents.pop_back();
        CHECK(failed(s, skipped, "continuity"));
        Recording gap = good;
        gap.frames.erase(gap.frames.begin() + 500);
        CHECK(failed(s, gap, "continuity"));
    }
    SECTION("speed limit") {
        Scenario slow = s;
        slow.speed_limit = 5.0;
        CHECK(failed(slow, good, "limits"));
    }
    SECTION("acceleration limit, per agent") {
        Scenario weak = s;
        weak.agents[1].ability.max_acceleration = 0.5;
        weak.agents[1].ability.max_braking = 0.5;
        const Summary summary = evaluate(weak, good, check_clearance(weak, good));
        std::size_t limit_failures = 0;
        for (const Failure& f : summary.failures) {
            if (f.check == "limits") {
                ++limit_failures;
                CHECK(f.detail.find("agent 12") != std::string::npos);
            }
        }
        CHECK(limit_failures == 1);
    }
    SECTION("clearance") {
        Scenario tight = s;
        tight.min_surface_gap = 35.0;  // the lanes are 33.4 m apart, surface to surface
        CHECK(failed(tight, good, "clearance"));
    }
    SECTION("missing or non-finite orders") {
        Recording missing = good;
        missing.coordination[5].missing_orders = 1;
        CHECK(failed(s, missing, "orders"));
        Recording broken = good;
        broken.coordination[5].orders[0].finite = false;
        CHECK(failed(s, broken, "orders"));
    }
}

TEST_CASE("host acceptance: the unavoidable case asks for a reported conflict", "[host][acceptance]") {
    const Scenario s = head_on_unavoidable();

    // The stand-in reports Valid and flies on: that must not pass.
    StandinCoordinator naive;
    Simulator naive_sim(s, naive, host_only());
    naive_sim.run();
    CHECK(naive_sim.time() == Approx(10.0));  // runs to its deadline; arrival is not asked
    const Summary naive_summary =
        evaluate(s, naive_sim.recording(), check_clearance(s, naive_sim.recording()));
    REQUIRE_FALSE(naive_summary.passed());
    for (const Failure& f : naive_summary.failures) CHECK(f.check == "conflict-report");
    // The collision itself is measured but excluded from the collision-free metric.
    CHECK(naive_summary.min_gap.gap < 0.0);

    ReportsConflict honest;
    Simulator honest_sim(s, honest, host_only());
    honest_sim.run();
    const Summary honest_summary =
        evaluate(s, honest_sim.recording(), check_clearance(s, honest_sim.recording()));
    INFO(format_summary(honest_summary));
    CHECK(honest_summary.passed());
    CHECK(honest_summary.host_assist_ticks > 0u);
    CHECK(honest_summary.status_counts[static_cast<std::size_t>(
              flightweave::Status::UnavoidableConflict)] > 0u);
    // Bounded recovery: braking at the fallback rate, nothing harder.
    CHECK(honest_summary.peak_acceleration <= 1.7 + 1e-6);
}

TEST_CASE("host coordinator: the stand-in's orders are well formed", "[host][coordinator]") {
    const Scenario s = head_on_ballistic();
    WorldState state;
    state.time = 0;
    for (const AgentSpec& a : s.agents) {
        BodyState body;
        body.position = a.start;
        body.velocity = a.start_velocity;
        state.bodies.push_back(body);
    }
    SnapshotBuffers buffers;
    SnapshotOptions options;
    options.shuffle_seed = 3;
    build_snapshot(s, state, 17, 0.05, options, buffers);
    StandinCoordinator coordinator;
    const TickOutput out = coordinator.step(buffers.snapshot);
    REQUIRE(out.committed);
    REQUIRE(out.orders.size() == 2);
    // Ascending id whatever the order of the snapshot arrays.
    CHECK(out.orders[0].id == 1u);
    CHECK(out.orders[1].id == 2u);
    const flightweave::Guidance& g = out.orders[0];
    CHECK(g.kind == flightweave::OrderKind::Velocity);
    CHECK(g.status == flightweave::Status::Valid);
    CHECK(g.velocity == Vec3{8, 0, 0});  // the realised velocity, not a wish
    CHECK(g.commit_time == 0.05);
    CHECK(g.issued_tick == 17u);
    CHECK(g.valid_until_tick == 19u);
    CHECK(length(g.acceleration) <= 1.8 + 1e-12);
    CHECK(g.acceleration.x > 0.0);
    CHECK(g.fallback_brake == Approx(1.7));
    CHECK(g.rest_velocity == Vec3{});
    CHECK(out.orders[1].kind == flightweave::OrderKind::None);
    CHECK(out.orders[1].status == flightweave::Status::NoControl);
    CHECK(coordinator.save().empty());
    CHECK(coordinator.state_hash() == 0u);
}

TEST_CASE("host coordinator: the core coordinator owns and restores its Memory",
          "[host][coordinator]") {
    const Scenario s = two_lanes();
    CoreCoordinator coordinator(scenario_config(s), scenario_limits(s));
    CHECK(std::string(coordinator.name()) == "flightweave::step");
    // Fresh: the reset value of Memory.
    const auto fresh = std::make_unique<flightweave::Memory>();
    CHECK(coordinator.memory() == *fresh);
    CHECK(coordinator.config().safety.min_surface_gap == s.min_surface_gap);

    const std::vector<std::byte> saved = coordinator.save();
    CHECK(saved.size() == sizeof(flightweave::Memory));
    CHECK(coordinator.restore(saved));
    CHECK(coordinator.memory() == *fresh);
    CHECK_FALSE(coordinator.restore(std::span<const std::byte>(saved.data(), 16)));

    // A changed Memory comes back through restore().
    auto changed = std::make_unique<flightweave::Memory>();
    changed->started = true;
    changed->tick = 41;
    changed->dt = 0.05;
    changed->seed = 7;
    std::vector<std::byte> bytes(sizeof(flightweave::Memory));
    std::memcpy(bytes.data(), changed.get(), bytes.size());
    REQUIRE(coordinator.restore(bytes));
    CHECK(coordinator.memory() == *changed);
    CHECK_FALSE(coordinator.memory() == *fresh);

    // Whatever the library decides about a tick, the seam reports it consistently: orders
    // only when committed, one per agent, and a simulator survives either outcome.
    CoreCoordinator live(scenario_config(s), scenario_limits(s));
    Simulator sim(s, live);
    REQUIRE(sim.valid());
    sim.run_until(1.0);
    for (const CoordinationRecord& record : sim.recording().coordination) {
        if (record.committed) {
            CHECK(record.missing_orders == 0u);
        } else {
            CHECK_FALSE(record.orders[0].fresh);
        }
    }
    for (const Frame& frame : sim.recording().frames) {
        REQUIRE(flightweave::is_finite(frame.agents[0].position));
        REQUIRE(flightweave::is_finite(frame.agents[1].velocity));
    }
}
