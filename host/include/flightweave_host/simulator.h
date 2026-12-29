// The reference host: fixed-step physics, slower coordination, and a complete record of
// what was realised.
//
// Time is counted in physics ticks; nothing accumulates floating-point time. Physics tick k
// is the state at time k / physics_hz. Coordination happens at every physics tick that is a
// multiple of physics_hz / coordination_hz (which must be a whole number), on the state at
// that instant, before the step that follows. Orders are received at once (the reference
// host has no command latency) and are in force until replaced; an order that is not
// replaced in time runs into its expiry branch inside the pilot.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/pilot.h"
#include "flightweave_host/scenario.h"

namespace fwhost {

// --- The record of a run ---------------------------------------------------------------

struct AgentSample {
    Vec3 position{};
    Vec3 velocity{};
    // Reported by the pilot for the step that ENDED at this tick (zero at the first tick).
    Vec3 acceleration{};
    Vec3 reference_velocity{};
    double tracking_error = 0;
    bool saturated = false;
};

struct Frame {
    std::uint64_t tick = 0;  // physics tick
    double time = 0;         // s
    std::vector<AgentSample> agents;  // parallel to Recording::ids
    bool intruder_present = false;
    Vec3 intruder_position{};
    // Hash of everything that determines the future at this tick: body states, the orders in
    // force and the coordinator's memory. Equal hashes at equal ticks mean equal runs.
    std::uint64_t state_hash = 0;
};

// The order in force for one agent after a coordination tick.
struct OrderRecord {
    bool present = false;  // false until the agent has received its first order
    flightweave::OrderKind kind = flightweave::OrderKind::None;
    flightweave::Status status = flightweave::Status::NoControl;
    flightweave::Reason reason = flightweave::Reason::None;
    flightweave::Phase phase = flightweave::Phase::Inactive;
    bool host_assist = false;
    Vec3 acceleration{};
    double acceleration_cap = 0;
    flightweave::Entity limiting_kind = flightweave::Entity::None;
    Id limiting_id = no_id;
    double predicted_gap = flightweave::infinity;
    double time_to_violation = flightweave::infinity;
    bool finite = true;  // every numeric field of the order was finite
    bool fresh = false;  // issued at this coordination tick (false: an older order still in force)
};

struct CoordinationRecord {
    std::uint64_t physics_tick = 0;
    flightweave::Tick tick = 0;  // Clock::tick
    bool committed = false;
    flightweave::TickStatus status = flightweave::TickStatus::InvalidInput;
    flightweave::Problem problem = flightweave::Problem::None;
    std::uint32_t missing_orders = 0;  // agents a committed tick gave no order to
    std::uint64_t command_hash = 0;    // canonical hash of the orders issued at this tick
    std::vector<OrderRecord> orders;   // parallel to Recording::ids
};

struct Recording {
    int physics_hz = 0;
    int coordination_hz = 0;
    std::vector<Id> ids;                           // Scenario::agents order
    std::vector<Frame> frames;                     // consecutive physics ticks
    std::vector<CoordinationRecord> coordination;  // ascending physics_tick
};

// The coordination record in force at physics tick `tick` (the latest at or before it), or
// nullptr when there is none in the recording.
const CoordinationRecord* coordination_at(const Recording& recording, std::uint64_t tick);

// Replay comparison. Frames are matched by physics tick, so a run restored from a save can
// be compared with the run it was saved from.
struct Divergence {
    bool diverged = false;
    std::uint64_t tick = 0;    // first physics tick whose state hashes differ
    std::size_t compared = 0;  // ticks present in both recordings
};
Divergence first_divergence(const Recording& a, const Recording& b);

// --- The simulator ---------------------------------------------------------------------

using PilotFactory = std::function<std::unique_ptr<Pilot>(const AgentSpec&)>;

struct SimOptions {
    // 0: take the rate from the scenario.
    int physics_hz = 0;
    int coordination_hz = 0;
    // What an order means to the default pilot. flightweave::reference unless a test or the
    // stand-in run substitutes reference_model.
    ReferenceFn reference = flightweave::reference;
    // Empty: a ReferencePilot per agent, built on `reference`.
    PilotFactory pilot_factory;
    SnapshotOptions snapshot{};
    // Give the library the pilot's feedback (status, achieved acceleration) each tick.
    bool feedback = true;
    // s. Keep flying this long after every agent has completed its final hold.
    double settle_extra = 0.0;
    // false: keep only the latest frame (long benchmark runs).
    bool record = true;
};

// Everything needed to carry on from one instant: bodies, pilots, orders, the coordinator's
// memory and the host's own bookkeeping. A copyable value.
struct Checkpoint {
    std::uint64_t physics_tick = 0;
    std::uint64_t coordination_count = 0;
    std::vector<BodyState> bodies;
    std::vector<std::shared_ptr<const Pilot>> pilots;
    std::vector<flightweave::Guidance> orders;
    std::vector<char> has_order;
    std::vector<std::uint64_t> issue_tick;
    std::vector<Vec3> velocity_at_coordination;
    std::vector<char> saturated_since_coordination;
    std::vector<std::int64_t> inside_since;
    std::int64_t settled_tick = -1;
    std::vector<std::byte> coordinator;
    Frame frame;
    CoordinationRecord last_coordination;
    bool has_coordination = false;
};

class Simulator {
public:
    // The coordinator must outlive the simulator. If the rates do not divide, valid() is
    // false and error() says so; such a simulator does not step.
    Simulator(const Scenario& scenario, Coordinator& coordinator, SimOptions options = {});

    bool valid() const { return error_.empty(); }
    const std::string& error() const { return error_; }

    // One physics tick (preceded by a coordination tick when one is due). Returns false, and
    // does nothing, once the run is finished.
    bool step();
    // Steps until finished.
    void run();
    // Steps until `seconds` of simulated time (or the end of the run).
    void run_until(double seconds);
    // The run is over: every controlled agent has completed its final hold (plus
    // SimOptions::settle_extra), or the latest deadline has been reached.
    bool finished() const { return finished_; }

    std::uint64_t physics_tick() const { return tick_; }
    double time() const;
    double physics_dt() const;
    double coordination_dt() const;
    const Scenario& scenario() const { return scenario_; }
    const std::vector<BodyState>& bodies() const { return bodies_; }
    const Recording& recording() const { return recording_; }
    std::uint64_t state_hash() const;

    // A05. save() at any tick; restore() into this or another Simulator built for the same
    // scenario and options (its coordinator is restored too). The recording restarts at the
    // saved tick.
    Checkpoint save() const;
    bool restore(const Checkpoint& checkpoint);

private:
    void coordinate();
    void push_frame(const std::vector<PilotOutput>* outputs);
    void update_finish();
    std::uint64_t compute_hash() const;

    Scenario scenario_;
    Coordinator* coordinator_ = nullptr;
    SimOptions options_;
    std::string error_;
    int physics_hz_ = 0;
    int coordination_hz_ = 0;
    std::uint64_t ratio_ = 1;

    std::uint64_t tick_ = 0;
    std::uint64_t coordination_count_ = 0;
    std::uint64_t end_tick_ = 0;
    bool finished_ = false;

    std::vector<BodyState> bodies_;
    std::vector<std::unique_ptr<Pilot>> pilots_;
    std::vector<flightweave::Guidance> orders_;
    std::vector<char> has_order_;
    std::vector<std::uint64_t> issue_tick_;
    std::vector<Vec3> velocity_at_coordination_;
    std::vector<char> saturated_since_coordination_;
    std::vector<std::int64_t> inside_since_;
    std::int64_t settled_tick_ = -1;
    std::vector<std::size_t> by_id_;  // agent indices in ascending id

    SnapshotBuffers buffers_;
    WorldState world_;
    Recording recording_;
};

// A render loop with a fixed-step accumulator: frames of 1 / render_hz seconds, each
// running as many whole physics steps as have become due. The accumulator counts in exact
// integer units of 1 / (render_hz * physics_hz) seconds, so the sequence of physics and
// coordination ticks, and with it every result, is the same at 24, 60 and 144 Hz.
// `on_frame`, if given, is called once per rendered frame with the interpolation fraction
// (0..1) toward the next physics step, for drawing only.
struct RenderLoopStats {
    std::uint64_t frames = 0;
    std::uint64_t physics_steps = 0;
    std::uint64_t most_steps_in_a_frame = 0;
};
RenderLoopStats run_render_loop(Simulator& simulator, int render_hz,
                                const std::function<void(const Simulator&, double)>& on_frame = {});

// Host-side canonical hash of one order (every field that steers a pilot or is reported).
std::uint64_t order_hash(const flightweave::Guidance& order);

}  // namespace fwhost
