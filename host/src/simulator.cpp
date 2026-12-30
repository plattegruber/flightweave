#include "flightweave_host/simulator.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <utility>

namespace fwhost {

using flightweave::Guidance;
using flightweave::length;

namespace {

// FNV-1a over 64-bit words. Not cryptographic; it only has to tell runs apart.
class Fnv {
public:
    void add(std::uint64_t word) {
        for (int i = 0; i < 8; ++i) {
            state_ ^= (word >> (8 * i)) & 0xFFu;
            state_ *= 0x100000001B3ULL;
        }
    }
    void add(double value) { add(std::bit_cast<std::uint64_t>(value)); }
    void add(Vec3 v) {
        add(v.x);
        add(v.y);
        add(v.z);
    }
    void add(const flightweave::Quat& q) {
        add(q.w);
        add(q.x);
        add(q.y);
        add(q.z);
    }
    std::uint64_t value() const { return state_; }

private:
    std::uint64_t state_ = 0xCBF29CE484222325ULL;
};

bool finite_order(const Guidance& g) {
    using flightweave::is_finite;
    return is_finite(g.velocity) && is_finite(g.acceleration) && is_finite(g.commit_time) &&
           is_finite(g.target_position) && is_finite(g.target_velocity) &&
           is_finite(g.target_acceleration) && is_finite(g.rest_velocity) &&
           is_finite(g.fallback_brake) && is_finite(g.acceleration_cap) &&
           !std::isnan(g.speed_cap);
}

OrderRecord make_record(const Guidance& g, bool fresh) {
    OrderRecord r;
    r.present = true;
    r.kind = g.kind;
    r.status = g.status;
    r.reason = g.reason;
    r.phase = g.phase;
    r.host_assist = g.host_assist;
    r.acceleration = g.acceleration;
    r.acceleration_cap = g.acceleration_cap;
    r.limiting_kind = g.limiting_kind;
    r.limiting_id = g.limiting_id;
    r.predicted_gap = g.closest_gap;
    r.time_to_violation = g.time_to_violation;
    r.finite = finite_order(g);
    r.fresh = fresh;
    r.hash = order_hash(g);
    return r;
}

}  // namespace

bool order_is_finite(const Guidance& order) { return finite_order(order); }

std::uint64_t order_hash(const Guidance& g) {
    Fnv h;
    h.add(static_cast<std::uint64_t>(g.id));
    h.add(static_cast<std::uint64_t>(g.kind));
    h.add(static_cast<std::uint64_t>(g.status));
    h.add(static_cast<std::uint64_t>(g.reason));
    h.add(static_cast<std::uint64_t>(g.phase));
    h.add(static_cast<std::uint64_t>(g.host_assist ? 1u : 0u));
    h.add(g.velocity);
    h.add(g.acceleration);
    h.add(g.commit_time);
    h.add(g.target_position);
    h.add(g.target_velocity);
    h.add(g.target_acceleration);
    h.add(g.target_offset);
    h.add(g.position_tolerance);
    h.add(g.velocity_tolerance);
    h.add(static_cast<std::uint64_t>(g.group));
    h.add(static_cast<std::uint64_t>(g.anchor_kind));
    h.add(static_cast<std::uint64_t>(g.anchor));
    h.add(g.control_point);
    h.add(g.speed_cap);
    h.add(g.acceleration_cap);
    h.add(g.rest_velocity);
    h.add(g.fallback_brake);
    h.add(static_cast<std::uint64_t>(g.issued_tick));
    h.add(static_cast<std::uint64_t>(g.valid_until_tick));
    h.add(static_cast<std::uint64_t>(g.has_orientation ? 1u : 0u));
    h.add(g.orientation);
    h.add(static_cast<std::uint64_t>(g.limiting_kind));
    h.add(static_cast<std::uint64_t>(g.limiting_id));
    h.add(g.time_to_closest);
    h.add(g.closest_gap);
    h.add(g.time_to_violation);
    // Release B, only in an order that uses it, so that the hash of every other order is what
    // it always was.
    if (g.has_orientation || g.kind == flightweave::OrderKind::Approach) {
        h.add(g.angular_velocity);
        h.add(static_cast<std::uint64_t>(g.socket));
        h.add(g.position);
        h.add(g.coast_acceleration);
        h.add(g.retreat_acceleration);
        h.add(g.retreat_time);
    }
    return h.value();
}

const CoordinationRecord* coordination_at(const Recording& recording, std::uint64_t tick) {
    const auto& list = recording.coordination;
    auto it = std::upper_bound(list.begin(), list.end(), tick,
                               [](std::uint64_t t, const CoordinationRecord& record) {
                                   return t < record.physics_tick;
                               });
    if (it == list.begin()) return nullptr;
    return &*(it - 1);
}

CommandDivergence first_command_divergence(const Recording& a, const Recording& b) {
    CommandDivergence result;
    std::size_t j = 0;
    for (const CoordinationRecord& mine : a.coordination) {
        while (j < b.coordination.size() && b.coordination[j].physics_tick < mine.physics_tick) ++j;
        if (j == b.coordination.size()) break;
        const CoordinationRecord& other = b.coordination[j];
        if (other.physics_tick != mine.physics_tick) continue;
        ++result.compared;
        Id first = no_id;
        for (std::size_t i = 0; i < a.ids.size(); ++i) {
            // By id: the two recordings need not list their agents in the same order.
            std::size_t k = b.ids.size();
            for (std::size_t m = 0; m < b.ids.size(); ++m) {
                if (b.ids[m] == a.ids[i]) k = m;
            }
            const bool same = k < other.orders.size() && i < mine.orders.size() &&
                              mine.orders[i].present == other.orders[k].present &&
                              mine.orders[i].hash == other.orders[k].hash;
            if (!same && (first == no_id || a.ids[i] < first)) first = a.ids[i];
        }
        if (first != no_id || mine.committed != other.committed) {
            result.diverged = true;
            result.physics_tick = mine.physics_tick;
            result.tick = mine.tick;
            result.agent = first;
            return result;
        }
    }
    return result;
}

Divergence first_divergence(const Recording& a, const Recording& b) {
    Divergence result;
    std::size_t i = 0;
    std::size_t j = 0;
    while (i < a.frames.size() && j < b.frames.size()) {
        const Frame& fa = a.frames[i];
        const Frame& fb = b.frames[j];
        if (fa.tick < fb.tick) {
            ++i;
        } else if (fb.tick < fa.tick) {
            ++j;
        } else {
            ++result.compared;
            if (fa.state_hash != fb.state_hash) {
                result.diverged = true;
                result.tick = fa.tick;
                return result;
            }
            ++i;
            ++j;
        }
    }
    return result;
}

Simulator::Simulator(const Scenario& scenario, Coordinator& coordinator, SimOptions options)
    : scenario_(scenario), coordinator_(&coordinator), options_(std::move(options)) {
    physics_hz_ = options_.physics_hz > 0 ? options_.physics_hz : scenario_.physics_hz;
    coordination_hz_ =
        options_.coordination_hz > 0 ? options_.coordination_hz : scenario_.coordination_hz;
    if (physics_hz_ <= 0 || coordination_hz_ <= 0 || physics_hz_ % coordination_hz_ != 0) {
        error_ = "the physics rate must be a whole multiple of the coordination rate";
        finished_ = true;
        return;
    }
    ratio_ = static_cast<std::uint64_t>(physics_hz_ / coordination_hz_);
    end_tick_ = static_cast<std::uint64_t>(
        std::llround(run_duration(scenario_) * static_cast<double>(physics_hz_)));

    const std::size_t n = scenario_.agents.size();
    if (!options_.pilot_factory) {
        const ReferenceFn reference = options_.reference;
        options_.pilot_factory = [reference](const AgentSpec&) {
            return std::unique_ptr<Pilot>(std::make_unique<ReferencePilot>(reference));
        };
    }
    bodies_.resize(n);
    orders_.resize(n);
    has_order_.assign(n, 0);
    issue_tick_.assign(n, 0);
    velocity_at_coordination_.resize(n);
    saturated_since_coordination_.assign(n, 0);
    inside_since_.assign(n, -1);
    by_id_.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const AgentSpec& spec = scenario_.agents[i];
        bodies_[i].position = spec.start;
        bodies_[i].velocity = spec.start_velocity;
        pilots_.push_back(options_.pilot_factory(spec));
        velocity_at_coordination_[i] = spec.start_velocity;
        by_id_[i] = i;
        recording_.ids.push_back(spec.id);
    }
    std::sort(by_id_.begin(), by_id_.end(), [this](std::size_t a, std::size_t b) {
        return scenario_.agents[a].id < scenario_.agents[b].id;
    });
    recording_.physics_hz = physics_hz_;
    recording_.coordination_hz = coordination_hz_;
    push_frame(nullptr);
    update_finish();
}

double Simulator::time() const {
    return static_cast<double>(tick_) / static_cast<double>(physics_hz_ > 0 ? physics_hz_ : 1);
}

double Simulator::physics_dt() const {
    return 1.0 / static_cast<double>(physics_hz_ > 0 ? physics_hz_ : 1);
}

double Simulator::coordination_dt() const {
    return 1.0 / static_cast<double>(coordination_hz_ > 0 ? coordination_hz_ : 1);
}

std::uint64_t Simulator::compute_hash() const {
    Fnv h;
    h.add(tick_);
    for (const std::size_t i : by_id_) {
        h.add(static_cast<std::uint64_t>(scenario_.agents[i].id));
        h.add(bodies_[i].position);
        h.add(bodies_[i].velocity);
        h.add(bodies_[i].orientation);
        h.add(bodies_[i].angular_velocity);
        h.add(static_cast<std::uint64_t>(has_order_[i] != 0 ? 1u : 0u));
        if (has_order_[i] != 0) {
            h.add(order_hash(orders_[i]));
            h.add(issue_tick_[i]);
        }
    }
    const IntruderState intruder = intruder_at(scenario_, time());
    h.add(static_cast<std::uint64_t>(intruder.present ? 1u : 0u));
    if (intruder.present) h.add(intruder.position);
    h.add(coordinator_->state_hash());
    return h.value();
}

std::uint64_t Simulator::state_hash() const {
    return recording_.frames.empty() ? 0 : recording_.frames.back().state_hash;
}

void Simulator::push_frame(const std::vector<PilotOutput>* outputs) {
    Frame frame;
    frame.tick = tick_;
    frame.time = time();
    frame.agents.resize(bodies_.size());
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        AgentSample& sample = frame.agents[i];
        sample.position = bodies_[i].position + origin_shift_;
        sample.velocity = bodies_[i].velocity;
        sample.reference_velocity = bodies_[i].velocity;
        if (outputs != nullptr) {
            sample.acceleration = (*outputs)[i].acceleration;
            sample.reference_velocity = (*outputs)[i].reference_velocity;
            sample.tracking_error = (*outputs)[i].tracking_error;
            sample.saturated = (*outputs)[i].saturated;
        }
    }
    const IntruderState intruder = intruder_at(scenario_, frame.time);
    frame.intruder_present = intruder.present;
    frame.intruder_position = intruder.position + origin_shift_;
    frame.state_hash = compute_hash();
    if (!options_.record) recording_.frames.clear();
    recording_.frames.push_back(std::move(frame));
}

void Simulator::set_finish(std::size_t index, Vec3 finish) {
    if (index >= scenario_.agents.size()) return;
    scenario_.agents[index].finish = finish;
    inside_since_[index] = -1;
    settled_tick_ = -1;
}

void Simulator::update_finish() {
    const std::int64_t now = static_cast<std::int64_t>(tick_);
    bool all_settled = true;
    bool any_controlled = false;
    const std::int64_t hold_ticks = static_cast<std::int64_t>(
        std::ceil(scenario_.finish.hold * static_cast<double>(physics_hz_) - 1e-9));
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const AgentSpec& spec = scenario_.agents[i];
        if (!spec.controlled) continue;
        any_controlled = true;
        const bool inside =
            length(bodies_[i].position - spec.finish) <= scenario_.finish.position_tolerance &&
            length(bodies_[i].velocity) < scenario_.finish.speed_tolerance;
        if (!inside) {
            inside_since_[i] = -1;
        } else if (inside_since_[i] < 0) {
            inside_since_[i] = now;
        }
        if (inside_since_[i] < 0 || now - inside_since_[i] < hold_ticks) all_settled = false;
    }
    if (any_controlled && all_settled && !scenario_.expect_unavoidable) {
        if (settled_tick_ < 0) settled_tick_ = now;
    } else {
        settled_tick_ = -1;
    }
    const std::int64_t extra = static_cast<std::int64_t>(
        std::llround(options_.settle_extra * static_cast<double>(physics_hz_)));
    if (settled_tick_ >= 0 && now - settled_tick_ >= extra) finished_ = true;
    if (tick_ >= end_tick_) finished_ = true;
}

void Simulator::coordinate() {
    const std::size_t n = bodies_.size();
    world_.time = time();
    world_.frame_revision = frame_revision_;
    world_.bodies = bodies_;
    world_.feedback.clear();
    if (options_.feedback) {
        world_.feedback.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            flightweave::Feedback& fb = world_.feedback[i];
            if (!scenario_.agents[i].controlled || coordination_count_ == 0 ||
                has_order_[i] == 0) {
                continue;
            }
            fb.has_achieved_acceleration = true;
            fb.achieved_acceleration = (bodies_[i].velocity - velocity_at_coordination_[i]) *
                                       static_cast<double>(coordination_hz_);
            if (saturated_since_coordination_[i] != 0) {
                fb.status = flightweave::PilotStatus::Saturated;
            } else if (orders_[i].kind == flightweave::OrderKind::Hold &&
                       length(orders_[i].target_position -
                              flightweave::point_position(bodies_[i].position,
                                                          bodies_[i].orientation,
                                                          orders_[i].control_point)) <=
                           orders_[i].position_tolerance) {
                fb.status = flightweave::PilotStatus::Arrived;
            } else {
                fb.status = flightweave::PilotStatus::Tracking;
            }
        }
    }
    build_snapshot(scenario_, world_, static_cast<flightweave::Tick>(coordination_count_),
                   coordination_dt(), options_.snapshot, buffers_);
    if (options_.tamper) options_.tamper(buffers_.snapshot.clock.tick, buffers_);
    const TickOutput out = coordinator_->step(buffers_.snapshot);

    CoordinationRecord record;
    record.physics_tick = tick_;
    record.tick = buffers_.snapshot.clock.tick;
    record.committed = out.committed;
    record.status = out.result.status;
    record.problem = out.result.problem;
    std::vector<char> fresh(n, 0);
    if (out.committed) {
        Fnv commands;
        // Orders are matched to bodies by id, never by position in the output.
        for (const std::size_t i : by_id_) {
            const Id id = scenario_.agents[i].id;
            const auto it = std::lower_bound(
                out.orders.begin(), out.orders.end(), id,
                [](const Guidance& g, Id wanted) { return g.id < wanted; });
            const Guidance* found = (it != out.orders.end() && it->id == id) ? &*it : nullptr;
            if (found == nullptr) {
                // Not sorted as promised, or missing: look once more the slow way.
                for (const Guidance& g : out.orders) {
                    if (g.id == id) found = &g;
                }
            }
            if (found == nullptr) {
                ++record.missing_orders;
                continue;
            }
            orders_[i] = *found;
            has_order_[i] = 1;
            issue_tick_[i] = tick_;
            fresh[i] = 1;
            commands.add(order_hash(*found));
        }
        commands.add(flightweave::hash(out.orders));
        record.command_hash = commands.value();
    }
    record.orders.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        if (has_order_[i] != 0) record.orders[i] = make_record(orders_[i], fresh[i] != 0);
    }
    if (!options_.record) recording_.coordination.clear();
    recording_.coordination.push_back(std::move(record));

    for (std::size_t i = 0; i < n; ++i) {
        velocity_at_coordination_[i] = bodies_[i].velocity;
        saturated_since_coordination_[i] = 0;
    }
    ++coordination_count_;
}

bool Simulator::step() {
    if (finished_) return false;
    if (tick_ % ratio_ == 0) coordinate();

    const std::size_t n = bodies_.size();
    const double h = physics_dt();
    std::vector<PilotOutput> outputs(n);
    for (std::size_t i = 0; i < n; ++i) {
        PilotInput input;
        input.order = has_order_[i] != 0 ? &orders_[i] : nullptr;
        input.coordination_dt = coordination_dt();
        input.seconds = static_cast<double>(tick_ - issue_tick_[i]) * h;
        input.dt = h;
        input.ability = scenario_.agents[i].ability;
        outputs[i] = pilots_[i]->advance(input, bodies_[i]);
        if (outputs[i].saturated) saturated_since_coordination_[i] = 1;
    }
    ++tick_;
    push_frame(&outputs);
    update_finish();
    return true;
}

void Simulator::run() {
    while (step()) {
    }
}

void Simulator::run_until(double seconds) {
    const std::uint64_t target = static_cast<std::uint64_t>(
        std::llround(std::max(seconds, 0.0) * static_cast<double>(physics_hz_)));
    while (tick_ < target && step()) {
    }
}

bool Simulator::rebase(Vec3 translation) {
    if (!valid() || !flightweave::is_finite(translation)) return false;
    const std::uint32_t revision = frame_revision_ + 1;
    if (!coordinator_->rebase(translation, revision)) return false;
    frame_revision_ = revision;
    origin_shift_ = origin_shift_ + translation;
    scenario_ = with_origin_shift(std::move(scenario_), -translation);
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        bodies_[i].position = bodies_[i].position - translation;
        // The positions an order carries: the point a Hold keeps, and for an Approach the
        // socket and the start of the body origin's motion.
        orders_[i].target_position = orders_[i].target_position - translation;
        if (orders_[i].kind == flightweave::OrderKind::Approach) {
            orders_[i].position = orders_[i].position - translation;
        }
        pilots_[i]->rebase(translation);
    }
    // The state hash covers positions, so it is a new one from here on; the frame of this
    // tick is restamped so that the recording has one hash per tick, that of the state the
    // run continues from.
    if (!recording_.frames.empty()) recording_.frames.back().state_hash = compute_hash();
    return true;
}

Checkpoint Simulator::save() const {
    Checkpoint c;
    c.physics_tick = tick_;
    c.coordination_count = coordination_count_;
    c.bodies = bodies_;
    for (const auto& pilot : pilots_) c.pilots.push_back(std::shared_ptr<const Pilot>(pilot->clone()));
    c.orders = orders_;
    c.has_order = has_order_;
    c.issue_tick = issue_tick_;
    c.velocity_at_coordination = velocity_at_coordination_;
    c.saturated_since_coordination = saturated_since_coordination_;
    c.inside_since = inside_since_;
    c.settled_tick = settled_tick_;
    c.coordinator = coordinator_->save();
    c.scenario = scenario_;
    c.origin_shift = origin_shift_;
    c.frame_revision = frame_revision_;
    if (!recording_.frames.empty()) c.frame = recording_.frames.back();
    if (!recording_.coordination.empty()) {
        c.last_coordination = recording_.coordination.back();
        c.has_coordination = true;
    }
    return c;
}

bool Simulator::restore(const Checkpoint& c) {
    const std::size_t n = scenario_.agents.size();
    if (!valid() || c.bodies.size() != n || c.pilots.size() != n || c.orders.size() != n ||
        c.has_order.size() != n || c.issue_tick.size() != n ||
        c.velocity_at_coordination.size() != n || c.saturated_since_coordination.size() != n ||
        c.inside_since.size() != n) {
        return false;
    }
    if (!coordinator_->restore(c.coordinator)) return false;
    tick_ = c.physics_tick;
    coordination_count_ = c.coordination_count;
    bodies_ = c.bodies;
    for (std::size_t i = 0; i < n; ++i) pilots_[i] = c.pilots[i]->clone();
    orders_ = c.orders;
    has_order_ = c.has_order;
    issue_tick_ = c.issue_tick;
    velocity_at_coordination_ = c.velocity_at_coordination;
    saturated_since_coordination_ = c.saturated_since_coordination;
    inside_since_ = c.inside_since;
    settled_tick_ = c.settled_tick;
    if (c.scenario.agents.size() == n) scenario_ = c.scenario;
    origin_shift_ = c.origin_shift;
    frame_revision_ = c.frame_revision;
    recording_.frames.clear();
    recording_.coordination.clear();
    if (c.has_coordination) recording_.coordination.push_back(c.last_coordination);
    Frame frame = c.frame;
    frame.state_hash = compute_hash();  // recomputed from the restored state, not copied
    recording_.frames.push_back(std::move(frame));
    finished_ = false;
    // Re-derive "finished" without disturbing the restored latches.
    const std::vector<std::int64_t> latches = inside_since_;
    const std::int64_t settled = settled_tick_;
    update_finish();
    inside_since_ = latches;
    settled_tick_ = settled;
    return true;
}

RenderLoopStats run_render_loop(Simulator& simulator, int render_hz,
                                const std::function<void(const Simulator&, double)>& on_frame) {
    RenderLoopStats stats;
    if (render_hz <= 0 || !simulator.valid()) return stats;
    const std::uint64_t physics_hz = static_cast<std::uint64_t>(
        std::llround(1.0 / simulator.physics_dt()));
    const std::uint64_t frame_units = physics_hz;                          // one rendered frame
    const std::uint64_t step_units = static_cast<std::uint64_t>(render_hz);  // one physics step
    std::uint64_t accumulator = 0;
    while (!simulator.finished()) {
        accumulator += frame_units;
        std::uint64_t steps = 0;
        while (accumulator >= step_units && simulator.step()) {
            accumulator -= step_units;
            ++steps;
        }
        ++stats.frames;
        stats.physics_steps += steps;
        stats.most_steps_in_a_frame = std::max(stats.most_steps_in_a_frame, steps);
        if (on_frame) {
            on_frame(simulator,
                     static_cast<double>(accumulator % step_units) / static_cast<double>(step_units));
        }
    }
    return stats;
}

}  // namespace fwhost
