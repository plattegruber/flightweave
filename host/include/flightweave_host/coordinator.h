// The coordination seam: one decision for every agent, 20 times a second.
//
// The simulator builds a Snapshot from realised state only and hands it to a Coordinator.
// CoreCoordinator is the real thing (flightweave::step with its Workspace and the previous /
// next Memory pair). StandinCoordinator is a deliberately naive substitute with no avoidance,
// used to validate the simulator, the checker and the traces independently of the core.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/pilot.h"
#include "flightweave_host/scenario.h"

namespace fwhost {

// --- Snapshot construction -----------------------------------------------------------

// Realised state at one instant; all the snapshot is built from.
struct WorldState {
    double time = 0;                 // s
    std::vector<BodyState> bodies;   // parallel to Scenario::agents
    std::vector<flightweave::Feedback> feedback;  // parallel; may be empty (no feedback)
    // Clock::frame_revision: how often the host has moved the reference origin (rebase).
    std::uint32_t frame_revision = 0;
};

struct SnapshotOptions {
    // How the crossing vessel is declared once it has appeared. It really does keep its
    // velocity, so the default claims no uncertainty; a host that trusts its track less
    // gives the allowance here.
    double intruder_velocity_uncertainty = 0.0;  // m/s
    double intruder_acceleration_bound = 0.0;    // m/s^2
    double contact_margin = 0.0;                 // m, extra clearance asked for every contact
    // Non-zero: the agent, group and contact arrays are shuffled, differently every tick
    // (A05). Results must not change.
    std::uint64_t shuffle_seed = 0;
};

// Owns the arrays a Snapshot points into.
struct SnapshotBuffers {
    std::vector<flightweave::Agent> agents;
    std::vector<flightweave::Group> groups;
    std::vector<flightweave::Contact> contacts;
    flightweave::Snapshot snapshot{};
};

// Fills `buffers` for coordination tick `tick` (period `dt`). Nothing of the future enters:
// the intruder is not in the snapshot before intruder_at(scenario, state.time) says it is
// present, and then only as its present position and velocity (a constant-velocity track of
// age zero). Obstacles are Contacts of kind Obstacle; the school is one School group whose
// frame is the fixed point Scenario::group_origin with each berth as a slot.
void build_snapshot(const Scenario& scenario, const WorldState& state, flightweave::Tick tick,
                    double dt, const SnapshotOptions& options, SnapshotBuffers& buffers);

// Capacities a Workspace must be bound for to run this scenario.
flightweave::Limits scenario_limits(const Scenario& scenario);
// The library configuration this scenario asks for (its minimum surface gap).
flightweave::Config scenario_config(const Scenario& scenario);

// --- The seam ------------------------------------------------------------------------

struct TickOutput {
    bool committed = false;
    flightweave::Result result{};
    // Valid until the next step(): one order per agent when committed, empty otherwise.
    std::span<const flightweave::Guidance> orders;
};

class Coordinator {
public:
    virtual ~Coordinator() = default;
    virtual const char* name() const = 0;
    virtual TickOutput step(const flightweave::Snapshot& world) = 0;
    // Everything that carries over from tick to tick, as bytes; restore() puts it back.
    virtual std::vector<std::byte> save() const = 0;
    virtual bool restore(std::span<const std::byte> state) = 0;
    // Hash of that state, for replay comparison.
    virtual std::uint64_t state_hash() const = 0;
    // The host moved the reference origin by `translation` (new position = old position -
    // translation) and will stamp `revision` on the snapshots that follow. A coordinator
    // that remembers positions moves them along; false if it cannot.
    virtual bool rebase(Vec3 translation, std::uint32_t revision) {
        static_cast<void>(translation);
        static_cast<void>(revision);
        return true;
    }
};

// flightweave::step, with the storage it needs. Memory is a quarter of a megabyte, so both
// copies live on the heap; after a committed tick `next` becomes `previous` by swapping the
// two pointers, and after a rejected tick nothing moves (the core has left next == previous
// and the orders in force simply age into their certified stop).
class CoreCoordinator final : public Coordinator {
public:
    CoreCoordinator(const flightweave::Config& config, const flightweave::Limits& limits);

    const char* name() const override { return "flightweave::step"; }
    TickOutput step(const flightweave::Snapshot& world) override;
    std::vector<std::byte> save() const override;
    bool restore(std::span<const std::byte> state) override;
    std::uint64_t state_hash() const override;
    bool rebase(Vec3 translation, std::uint32_t revision) override;

    bool workspace_bound() const { return workspace_.bound(); }
    // Optional detail for diagnosis; neither changes any outcome. With debug on, the
    // AgentDebug records of every committed tick are kept (of one agent if `only` is set).
    void enable_debug(Id only = no_id);
    const std::vector<flightweave::AgentDebug>& debug_log() const { return debug_log_; }
    // Wall time of each flightweave::step call, seconds, in call order.
    const std::vector<double>& step_seconds() const { return step_seconds_; }
    const flightweave::Memory& memory() const { return *previous_; }
    flightweave::Workspace& workspace() { return workspace_; }
    flightweave::Config& config() { return config_; }

private:
    flightweave::Config config_;
    std::vector<std::byte> storage_;
    flightweave::Workspace workspace_;
    std::unique_ptr<flightweave::Memory> previous_;
    std::unique_ptr<flightweave::Memory> next_;
    std::vector<flightweave::Guidance> output_;
    std::vector<flightweave::AgentDebug> debug_sink_;
    std::vector<flightweave::AgentDebug> debug_log_;
    std::vector<double> step_seconds_;
};

struct StandinOptions {
    double speed_fraction = 0.95;         // of Ability::max_speed
    double acceleration_fraction = 0.90;  // of Ability::max_acceleration
    double brake_fraction = 0.85;         // of max_braking, for the expiry branch
    double arrival_brake_fraction = 0.60;  // of max_braking, for the arrival curve
    double settle_time = 1.25;            // s, the exponential tail of the arrival curve
    double response_time = 0.5;           // s, velocity error to acceleration
    std::uint32_t grace_ticks = 1;        // orders stay valid for 1 + this many periods
    double hold_position = 0.5;           // m: inside both, a Hold is issued
    double hold_speed = 0.10;             // m/s
};

// NOT a solution to anything: every Active agent flies a straight line to its berth or
// destination with arrival braking, and holds there. No avoidance of any kind. It exists so
// that the simulator, pilot, checker and traces can be exercised (and so that the checker
// can be shown to catch the collisions this produces).
class StandinCoordinator final : public Coordinator {
public:
    explicit StandinCoordinator(StandinOptions options = {});

    const char* name() const override { return "stand-in (straight line, no avoidance)"; }
    TickOutput step(const flightweave::Snapshot& world) override;
    std::vector<std::byte> save() const override { return {}; }
    bool restore(std::span<const std::byte> state) override { return state.empty(); }
    std::uint64_t state_hash() const override { return 0; }

private:
    StandinOptions options_;
    std::vector<flightweave::Guidance> output_;
};

}  // namespace fwhost
