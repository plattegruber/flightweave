#include "flightweave_host/docking.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

namespace fwhost {

using flightweave::Agent;
using flightweave::Contact;
using flightweave::DockingCommand;
using flightweave::FlightState;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Phase;
using flightweave::Quat;
using flightweave::Socket;
using flightweave::Status;
using flightweave::conjugate;
using flightweave::cross;
using flightweave::dot;
using flightweave::length;
using flightweave::rotate;

namespace {

std::uint64_t splitmix(std::uint64_t& state) {
    state += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

template <typename T>
void shuffle_items(std::vector<T>& items, std::uint64_t& state) {
    for (std::size_t i = items.size(); i > 1; --i) {
        std::swap(items[i - 1], items[static_cast<std::size_t>(splitmix(state) % i)]);
    }
}

double uniform(std::uint64_t& state) {  // (0, 1]
    return (static_cast<double>(splitmix(state) >> 11) + 1.0) * 0x1.0p-53;
}

Vec3 normal3(std::uint64_t& state) {
    const auto one = [&] {
        const double r = std::sqrt(-2.0 * std::log(uniform(state)));
        return r * std::cos(6.283185307179586 * uniform(state));
    };
    const double x = one();
    const double y = one();
    return {x, y, one()};
}

void mix(std::uint64_t& h, std::uint64_t value) {
    h = (h ^ value) * 0x100000001B3ULL;
    h ^= h >> 29;
}
void mix(std::uint64_t& h, double value) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof bits);
    mix(h, bits);
}
void mix(std::uint64_t& h, const BodyState& b) {
    for (const Vec3& v : {b.position, b.velocity, b.angular_velocity}) {
        mix(h, v.x);
        mix(h, v.y);
        mix(h, v.z);
    }
    mix(h, b.orientation.w);
    mix(h, b.orientation.x);
    mix(h, b.orientation.y);
    mix(h, b.orientation.z);
}

// `v` made shorter by at most `by`, keeping its direction.
Vec3 shortened(Vec3 v, double by) {
    const double size = length(v);
    return size <= by ? Vec3{} : v * ((size - by) / size);
}

bool flies(const Agent& a) { return a.state == FlightState::Active; }
bool latched(const Agent& a) {
    return a.state == FlightState::Excluded && a.docking.socket != no_id;
}

void shift_order(Guidance& order, Vec3 translation) {
    order.target_position = order.target_position - translation;
    if (order.kind == OrderKind::Approach) order.position = order.position - translation;
}

}  // namespace

const DroneOutcome* DockingResult::find(Id id) const {
    for (const DroneOutcome& d : drones) {
        if (d.id == id) return &d;
    }
    return nullptr;
}

double DockingResult::mark(const std::string& name) const {
    const auto it = marks.find(name);
    return it == marks.end() ? -1.0 : it->second;
}

std::uint64_t DockingResult::conflicts() const {
    std::uint64_t n = 0;
    for (const DroneOutcome& d : drones) n += d.conflicts;
    return n;
}

DockingChecker docking_checker(const DockingScene& scene) {
    std::vector<CheckedAgent> agents;
    for (const DroneSpec& d : scene.drones) {
        CheckedAgent c;
        c.id = d.agent.id;
        c.radius = d.agent.proxy.radius;
        c.hull = d.hull;
        c.shoe = d.agent.control_point;
        c.max_speed = d.agent.ability.max_speed;
        c.max_acceleration = std::max(d.agent.ability.max_acceleration,
                                      d.agent.ability.max_braking) *
                             std::max(scene.pilot.thrust_gain, 1.0);
        c.max_turn_rate = d.agent.ability.turn_rate;
        c.max_turn_acceleration = d.agent.ability.turn_acceleration;
        agents.push_back(c);
    }
    std::vector<CheckedVessel> vessels;
    for (const VesselSpec& v : scene.vessels) vessels.push_back({v.id, v.radius, v.hull});
    return DockingChecker(std::move(agents), std::move(vessels), scene.check);
}

// --- The flight --------------------------------------------------------------------------

DockingSim::DockingSim(const DockingScene& scene, Coordinator* coordinator)
    : scene_(&scene),
      coordinator_(coordinator),
      ratio_(static_cast<std::uint64_t>(std::max(scene.physics_hz / scene.coordination_hz, 1))),
      coordination_(1),
      end_tick_(static_cast<std::uint64_t>(std::llround(scene.duration * scene.physics_hz))),
      silent_(coordinator == nullptr),
      sockets_(scene.sockets),
      groups_(scene.groups),
      noise_state_(scene.seed ^ 0xD0C4'1A7E'5EED'0001ULL),
      checker_(docking_checker(scene)) {
    const std::size_t n = scene.drones.size();
    for (const VesselSpec& spec : scene.vessels) {
        Vessel v;
        v.body = spec.start;
        v.present = v.reported = spec.appears;
        vessels_.push_back(v);
    }
    ReferencePilotOptions options = scene.pilot;
    options.turns = true;
    for (const DroneSpec& spec : scene.drones) {
        agents_.push_back(spec.agent);
        BodyState body;
        body.position = spec.agent.position;
        body.velocity = spec.agent.velocity;
        body.orientation = spec.agent.orientation;
        body.angular_velocity = spec.agent.angular_velocity;
        bodies_.push_back(body);
        pilots_.push_back(scene.pilot_factory
                              ? scene.pilot_factory(spec)
                              : std::make_unique<ReferencePilot>(flightweave::reference, options));
        DroneOutcome outcome;
        outcome.id = spec.agent.id;
        outcomes_.push_back(outcome);
    }
    mounts_.resize(n);
    push_.resize(n);
    answers_.resize(n);
    orders_.resize(n);
    has_order_.resize(n, 0);
    received_.resize(n, 0);
    on_the_way_.resize(n);
    velocity_before_.resize(n);
    short_of_.resize(n, 0.0);
    ready_since_.resize(n, -1.0);
    script_at_.resize(scene.scripts.size(), 0);
    for (std::size_t i = 0; i < n; ++i) {
        velocity_before_[i] = bodies_[i].velocity;
        if (!latched(agents_[i])) continue;
        const Socket* s = socket(agents_[i].docking.socket);
        if (s == nullptr || vessel(s->owner) == vessels_.size()) {
            failures_.push_back({"scene", "a drone starts latched in a socket that is not there"});
            agents_[i].docking = {};
            continue;
        }
        mounts_[i] = {vessel(s->owner), *s, {}, {}};
        bodies_[i] = mounted(mounts_[i], i);
        outcomes_[i].latched = 0;
    }
}

DockingSim::DockingSim(const DockingSim& o)
    : scene_(o.scene_),
      coordinator_(o.coordinator_),
      tick_(o.tick_),
      ratio_(o.ratio_),
      coordination_(o.coordination_),
      end_tick_(o.end_tick_),
      finished_(o.finished_),
      silent_(o.silent_),
      agents_(o.agents_),
      bodies_(o.bodies_),
      vessels_(o.vessels_),
      sockets_(o.sockets_),
      groups_(o.groups_),
      mounts_(o.mounts_),
      push_(o.push_),
      answers_(o.answers_),
      orders_(o.orders_),
      has_order_(o.has_order_),
      received_(o.received_),
      on_the_way_(o.on_the_way_),
      velocity_before_(o.velocity_before_),
      short_of_(o.short_of_),
      script_at_(o.script_at_),
      ready_since_(o.ready_since_),
      noise_state_(o.noise_state_),
      frame_revision_(o.frame_revision_),
      outcomes_(o.outcomes_),
      marks_(o.marks_),
      log_(o.log_),
      failures_(o.failures_),
      order_hash_(o.order_hash_),
      committed_ticks_(o.committed_ticks_),
      rejected_ticks_(o.rejected_ticks_),
      first_problem_(o.first_problem_),
      last_result_(o.last_result_),
      checker_(o.checker_) {
    // The snapshot is not taken along: its spans would point into the other one.
    pilots_.reserve(o.pilots_.size());
    for (const std::unique_ptr<Pilot>& p : o.pilots_) pilots_.push_back(p->clone());
}

DockingSim DockingSim::without_orders() const {
    DockingSim copy(*this);
    copy.silent_ = true;
    copy.finished_ = false;
    copy.end_tick_ = std::numeric_limits<std::uint64_t>::max();
    copy.checker_.clear_report();
    return copy;
}

double DockingSim::time() const {
    return static_cast<double>(tick_) / static_cast<double>(scene_->physics_hz);
}
double DockingSim::coordination_dt() const {
    return static_cast<double>(ratio_) / static_cast<double>(scene_->physics_hz);
}

std::size_t DockingSim::drone(Id id) const {
    std::size_t i = 0;
    while (i < scene_->drones.size() && scene_->drones[i].agent.id != id) ++i;
    return i;
}
std::size_t DockingSim::vessel(Id id) const {
    std::size_t v = 0;
    while (v < scene_->vessels.size() && scene_->vessels[v].id != id) ++v;
    return v;
}
Socket* DockingSim::socket(Id id) {
    for (Socket& s : sockets_) {
        if (s.id == id) return &s;
    }
    return nullptr;
}

ShoeError DockingSim::shoe(Id id, Id socket_id) const {
    const Socket* found = nullptr;
    for (const Socket& s : sockets_) {
        if (s.id == socket_id) found = &s;
    }
    for (const Socket& s : scene_->sockets) {
        if (found == nullptr && s.id == socket_id) found = &s;
    }
    const std::size_t i = drone(id);
    if (found == nullptr || i == agents_.size() || vessel(found->owner) == vessels_.size()) {
        ShoeError none;
        none.depth = none.position = flightweave::infinity;
        return none;
    }
    return shoe_error(bodies_[i], agents_[i].control_point, vessel_body(found->owner), *found);
}

double DockingSim::centre_distance(Id drone_id, Id vessel_id) const {
    return length(body(drone_id).position - vessel_body(vessel_id).position);
}

const flightweave::GroupReport* DockingSim::group_report(Id group) const {
    auto* core = dynamic_cast<CoreCoordinator*>(coordinator_);
    if (core == nullptr || !last_result_.committed) return nullptr;
    for (const flightweave::GroupReport& r : core->workspace().group_reports()) {
        if (r.id == group) return &r;
    }
    return nullptr;
}

// --- What the host does --------------------------------------------------------------------

void DockingSim::note(const std::string& text) {
    char at[32];
    std::snprintf(at, sizeof at, "%8.3f s  ", time());
    log_.push_back(at + text);
}

double DockingSim::mark(const std::string& name) const {
    const auto it = marks_.find(name);
    return it == marks_.end() ? -1.0 : it->second;
}

void DockingSim::expect(bool holds, const std::string& what) {
    if (holds) return;
    note("EXPECTED: " + what);
    char at[32];
    std::snprintf(at, sizeof at, " (at %.3f s)", time());
    failures_.push_back({"host", what + at});
}

void DockingSim::commit(Id id, Id socket_id) {
    flightweave::Docking& d = agent(id).docking;
    d.socket = socket_id;
    d.command = DockingCommand::Approach;
    ready_since_[drone(id)] = -1;
    note("host: " + std::to_string(id) + " is committed to socket " + std::to_string(socket_id));
}

void DockingSim::withdraw(Id id) {
    agent(id).docking.command = DockingCommand::Withdraw;
    note("host: " + std::to_string(id) + " is to withdraw");
}

void DockingSim::forget(Id id) {
    flightweave::Docking& d = agent(id).docking;
    d.command = DockingCommand::None;
    d.socket = no_id;
    note("host: " + std::to_string(id) + " has nothing to do with a socket any more");
}

void DockingSim::latch(Id id) {
    const std::size_t i = drone(id);
    Agent& a = agents_[i];
    const Socket* s = socket(a.docking.socket);
    if (s == nullptr || vessel(s->owner) == vessels_.size()) {
        expect(false, "a latch closes on a socket that is there");
        return;
    }
    // Where it is and how it is turned now, in the owner's axes: this is where it stays, until it
    // has been drawn into the seat.
    const std::size_t v = vessel(s->owner);
    const BodyState& owner = vessels_[v].body;
    const Quat back = conjugate(owner.orientation);
    const Vec3 shoe = bodies_[i].position + rotate(bodies_[i].orientation, a.control_point);
    Mount m;
    m.vessel = v;
    m.socket = *s;
    m.offset = rotate(back, shoe - owner.position) - s->position;
    m.twist = rotation_between(s->orientation, back * bodies_[i].orientation);
    mounts_[i] = m;
    a.state = FlightState::Excluded;
    a.docking.command = DockingCommand::None;
    has_order_[i] = 0;
    ready_since_[i] = -1;
    outcomes_[i].latched = time();
    char text[128];
    std::snprintf(text, sizeof text, "host: %llu is latched, %.1f mm and %.3f deg off",
                  static_cast<unsigned long long>(id), length(m.offset) * 1e3,
                  length(m.twist) * 57.29577951308232);
    note(text);
}

void DockingSim::let_go(Id id) {
    const std::size_t i = drone(id);
    if (!latched(agents_[i])) {
        expect(false, "a drone that is let go is latched");
        return;
    }
    agents_[i].state = FlightState::Active;
    agents_[i].docking.command = DockingCommand::Withdraw;
    // The body keeps what it has: the velocity of its place on the owner, and its turn rate.
    bodies_[i] = mounted(mounts_[i], i);
    velocity_before_[i] = bodies_[i].velocity;
    has_order_[i] = 0;
    on_the_way_[i].clear();
    pilots_[i]->wake(bodies_[i]);
    outcomes_[i].released = time();
    note("host: " + std::to_string(id) + " is let go");
}

void DockingSim::push(Id id, Vec3 acceleration) { push_[drone(id)] = acceleration; }

void DockingSim::report_vessel(Id id, bool reported) { vessels_[vessel(id)].reported = reported; }

void DockingSim::place_vessel(Id id, const BodyState& state) {
    Vessel& v = vessels_[vessel(id)];
    v.body = state;
    v.present = v.reported = true;
}
void DockingSim::remove_vessel(Id id) {
    Vessel& v = vessels_[vessel(id)];
    v.present = v.reported = false;
}
void DockingSim::accelerate_vessel(Id id, Vec3 acceleration, Vec3 angular_acceleration) {
    Vessel& v = vessels_[vessel(id)];
    v.acceleration = acceleration;
    v.angular_acceleration = angular_acceleration;
}

bool DockingSim::rebase(Vec3 translation) {
    ++frame_revision_;
    if (coordinator_ != nullptr && !coordinator_->rebase(translation, frame_revision_)) return false;
    for (BodyState& b : bodies_) b.position = b.position - translation;
    for (Vessel& v : vessels_) v.body.position = v.body.position - translation;
    for (Agent& a : agents_) a.destination = a.destination - translation;
    for (flightweave::Group& g : groups_) g.frame.position = g.frame.position - translation;
    for (Guidance& g : answers_) shift_order(g, translation);
    for (Guidance& g : orders_) shift_order(g, translation);
    for (std::vector<Guidance>& queue : on_the_way_) {
        for (Guidance& g : queue) shift_order(g, translation);
    }
    for (const std::unique_ptr<Pilot>& p : pilots_) p->rebase(translation);
    checker_.rebase(translation);
    note("host: the reference origin is moved");
    return true;
}

bool DockingSim::save_and_restore() {
    if (coordinator_ == nullptr) return false;
    const std::vector<std::byte> bytes = coordinator_->save();
    return !bytes.empty() && coordinator_->restore(bytes);
}

void DockingSim::host_programme() {
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const Agent& a = agents_[i];
        const Guidance& last = answers_[i];
        // Only the answer to the snapshot before this one counts.
        const bool fresh = last.id == a.id && last.issued_tick + 1 == coordination_;
        const bool ready = fresh && flies(a) && last.phase == Phase::ReadyToLatch &&
                           a.docking.command == DockingCommand::Approach;
        if (!ready) {
            ready_since_[i] = -1;
        } else {
            const double since = time() - coordination_dt();
            if (ready_since_[i] < 0) ready_since_[i] = since;
            if (since - ready_since_[i] >= scene_->latch_after - 1e-9) latch(a.id);
        }
        if (scene_->lets_go && fresh && latched(a) && last.phase == Phase::ReadyToRelease &&
            a.docking.command == DockingCommand::Withdraw) {
            let_go(a.id);
        }
    }
    for (std::size_t k = 0; k < script_at_.size(); ++k) {
        const HostScript& script = scene_->scripts[k];
        if (script_at_[k] == script.size()) continue;
        const HostStep& next = script[script_at_[k]];
        if (next.when && !next.when(*this)) continue;
        note("script: " + next.name);
        ++script_at_[k];
        if (next.act) next.act(*this);
    }
    if (scene_->watch) scene_->watch(*this);
}

// --- The coordination tick -------------------------------------------------------------------

void DockingSim::describe_world(DockingBuffers& out, std::uint64_t shuffle) const {
    SnapshotBuffers& b = out.base;
    b.agents = agents_;
    b.groups = groups_;
    b.contacts.clear();
    out.sockets = sockets_;
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        b.agents[i].position = bodies_[i].position;
        b.agents[i].velocity = bodies_[i].velocity;
        b.agents[i].orientation = bodies_[i].orientation;
        b.agents[i].angular_velocity = bodies_[i].angular_velocity;
    }
    for (std::size_t v = 0; v < vessels_.size(); ++v) {
        if (!vessels_[v].present || !vessels_[v].reported) continue;
        const VesselSpec& spec = scene_->vessels[v];
        const BodyState& body = vessels_[v].body;
        Contact c;
        c.id = spec.id;
        c.kind = spec.kind;
        c.position = body.position;
        c.velocity = body.velocity;
        c.orientation = body.orientation;
        c.angular_velocity = body.angular_velocity;
        c.proxy.radius = spec.radius;
        c.velocity_uncertainty = spec.velocity_uncertainty;
        c.acceleration_bound = spec.acceleration_bound;
        if (spec.declares) {
            c.acceleration = vessels_[v].acceleration;
            c.angular_acceleration = vessels_[v].angular_acceleration;
        }
        b.contacts.push_back(c);
    }
    if (shuffle != 0) {
        std::uint64_t rng = shuffle ^ (coordination_ * 0xD1B54A32D192ED03ULL);
        shuffle_items(b.agents, rng);
        shuffle_items(b.groups, rng);
        shuffle_items(b.contacts, rng);
        shuffle_items(out.sockets, rng);
    }
    flightweave::Snapshot& s = b.snapshot;
    s = {};
    s.clock.tick = coordination_;
    s.clock.dt = coordination_dt();
    s.clock.seed = scene_->seed;
    s.clock.frame_revision = frame_revision_;
    s.agents = b.agents;
    s.groups = b.groups;
    s.contacts = b.contacts;
    s.sockets = out.sockets;
}

void DockingSim::deliver(std::size_t i, const Guidance* order) {
    const auto accept = [&](const Guidance& g) {
        if (g.id == no_id) return;  // lost: the pilot flies on with what it has
        orders_[i] = g;
        has_order_[i] = 1;
        received_[i] = tick_;
    };
    if (scene_->latency <= 0) {
        if (order != nullptr) accept(*order);
        return;
    }
    std::vector<Guidance>& queue = on_the_way_[i];
    queue.push_back(order != nullptr ? *order : Guidance{});
    if (queue.size() > static_cast<std::size_t>(scene_->latency)) {
        accept(queue.front());
        queue.erase(queue.begin());
    }
}

void DockingSim::observe(std::size_t i, const Guidance& g) {
    DroneOutcome& o = outcomes_[i];
    const Guidance& before = answers_[i];
    const double t = time();
    const bool approach = g.kind == OrderKind::Approach;
    const bool was = before.kind == OrderKind::Approach;
    if (g.phase == Phase::Align && o.on_station < 0) o.on_station = t;
    if (approach && !was) {
        ++o.entries;
        if (o.entered < 0) o.entered = t;
    }
    if (g.phase == Phase::ReadyToLatch && o.ready < 0) o.ready = t;
    if (g.phase == Phase::ReadyToRelease && o.granted < 0) o.granted = t;
    if (was && !approach && flies(agents_[i])) o.left = t;
    if (g.status == Status::UnavoidableConflict) ++o.conflicts;
    if (g.phase == Phase::Withdraw && agents_[i].docking.command == DockingCommand::Approach &&
        (before.phase == Phase::FinalApproach || before.phase == Phase::ReadyToLatch)) {
        ++o.turned_back;
    }
    ++o.reasons[static_cast<std::size_t>(g.reason) % o.reasons.size()];
    if (g.phase != before.phase || g.status != before.status) {
        std::string text = std::to_string(g.id) + ": " + describe(g.phase) + ", " +
                           describe(g.status) + ", " + describe(g.reason);
        if (g.limiting_kind != flightweave::Entity::None) {
            text += " (" + std::to_string(g.limiting_id) + ")";
        }
        note(text);
    }
    o.phase = g.phase;
    o.status = g.status;
    o.reason = g.reason;
}

void DockingSim::take_orders(const TickOutput& out) {
    last_result_ = out.result;
    if (!out.committed) {
        ++rejected_ticks_;
        if (first_problem_ == flightweave::Problem::None) {
            first_problem_ = out.result.problem;
            note(std::string("the tick was rejected: ") + describe(out.result.problem));
        }
        for (std::size_t i = 0; i < agents_.size(); ++i) deliver(i, nullptr);
        return;
    }
    ++committed_ticks_;
    mix(order_hash_, flightweave::hash(out.orders));
    if (auto* core = dynamic_cast<CoreCoordinator*>(coordinator_)) {
        for (const flightweave::AgentDebug& d : core->workspace().debug()) {
            const std::size_t i = drone(d.id);
            if (i < agents_.size() && flies(agents_[i])) {
                outcomes_[i].worst_tier = std::max(outcomes_[i].worst_tier, int{d.tier});
            }
        }
    }
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const Guidance* mine = nullptr;
        for (const Guidance& g : out.orders) {
            if (g.id == agents_[i].id) mine = &g;
        }
        if (mine != nullptr) {
            observe(i, *mine);
            answers_[i] = *mine;
        }
        const bool lost = scene_->loses && scene_->loses(*this, agents_[i].id);
        deliver(i, lost ? nullptr : mine);
    }
}

void DockingSim::coordinate() {
    if (silent_) {
        for (std::size_t i = 0; i < agents_.size(); ++i) deliver(i, nullptr);
        ++coordination_;
        return;
    }
    // What the pilots have to say of the period that is over.
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        flightweave::Feedback fb;
        if (scene_->feedback && flies(agents_[i]) && has_order_[i] != 0) {
            fb.has_achieved_acceleration = true;
            fb.achieved_acceleration =
                (bodies_[i].velocity - velocity_before_[i]) * (1.0 / coordination_dt());
            // "The order is not being met": a tenth of what the body has was missing on average.
            // A correction on top of an order at the cap is cut off every now and then, and that
            // is no reason to plan with less. Nor is thrust that answers late, which is what
            // Ability::response_time is for.
            const double most = 0.1 * agents_[i].ability.max_acceleration * coordination_dt();
            const bool cut = short_of_[i] > most && scene_->pilot.thrust_lag <= 0;
            fb.status = cut ? flightweave::PilotStatus::Saturated
                            : flightweave::PilotStatus::Tracking;
        }
        agents_[i].feedback = fb;
        velocity_before_[i] = bodies_[i].velocity;
        short_of_[i] = 0;
    }
    host_programme();
    if (silent_) {  // a script has just stopped the orders
        for (std::size_t i = 0; i < agents_.size(); ++i) deliver(i, nullptr);
        ++coordination_;
        return;
    }
    describe_world(buffers_, scene_->shuffle_seed);
    const MeasurementNoise& noise = scene_->noise;
    if (noise.position > 0 || noise.velocity > 0 || noise.angle > 0 || noise.rate > 0) {
        for (std::size_t i = 0; i < agents_.size(); ++i) {
            // By drone and not by place in the array, which may be shuffled.
            const Vec3 dp = normal3(noise_state_) * noise.position;
            const Vec3 dv = normal3(noise_state_) * noise.velocity;
            const Vec3 da = normal3(noise_state_) * noise.angle;
            const Vec3 dw = normal3(noise_state_) * noise.rate;
            for (Agent& a : buffers_.base.agents) {
                if (a.id != agents_[i].id || latched(a)) continue;
                a.position = a.position + dp;
                a.velocity = a.velocity + dv;
                a.orientation = turned_by(a.orientation, da);
                a.angular_velocity = a.angular_velocity + dw;
            }
        }
    }
    take_orders(coordinator_->step(buffers_.base.snapshot));
    ++coordination_;
}

// --- Physics -----------------------------------------------------------------------------------

BodyState DockingSim::mounted(const Mount& m, std::size_t i) const {
    const BodyState& owner = vessels_[m.vessel].body;
    BodyState b;
    const Quat seated = rotation(m.twist) * m.socket.orientation;  // owner axes
    b.orientation = owner.orientation * seated;
    const double n = std::sqrt(flightweave::norm_squared(b.orientation));
    b.orientation = {b.orientation.w / n, b.orientation.x / n, b.orientation.y / n,
                     b.orientation.z / n};
    const Vec3 arm = rotate(owner.orientation, m.socket.position + m.offset) -
                     rotate(b.orientation, agents_[i].control_point);
    b.position = owner.position + arm;
    b.velocity = owner.velocity + cross(owner.angular_velocity, arm);
    b.angular_velocity = owner.angular_velocity;
    return b;
}

void DockingSim::advance_vessels(double h) {
    for (std::size_t v = 0; v < vessels_.size(); ++v) {
        Vessel& it = vessels_[v];
        const std::vector<VesselSpec::Leg>& legs = scene_->vessels[v].legs;
        while (it.leg < legs.size() && time() >= legs[it.leg].from - 1e-9) {
            it.acceleration = legs[it.leg].acceleration;
            it.angular_acceleration = legs[it.leg].angular_acceleration;
            ++it.leg;
        }
        if (!it.present) continue;
        BodyState& b = it.body;
        b.position = b.position + b.velocity * h + it.acceleration * (0.5 * h * h);
        b.velocity = b.velocity + it.acceleration * h;
        const Vec3 rate = b.angular_velocity + it.angular_acceleration * h;
        if (rate != Vec3{} || b.angular_velocity != Vec3{}) {
            b.orientation = turned_by(b.orientation, (b.angular_velocity + rate) * (0.5 * h));
        }
        b.angular_velocity = rate;
    }
}

void DockingSim::advance_drones(double h) {
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const Agent& a = agents_[i];
        if (latched(a)) {
            Mount& m = mounts_[i];
            m.offset = shortened(m.offset, scene_->latch_speed * h);
            m.twist = shortened(m.twist, scene_->latch_rate * h);
            bodies_[i] = mounted(m, i);
            continue;
        }
        PilotInput in;
        in.coordination_dt = coordination_dt();
        in.dt = h;
        in.ability = a.ability;
        in.push = push_[i];
        flightweave::SocketTrack track;
        if (flies(a) && has_order_[i] != 0) {
            in.order = &orders_[i];
            in.seconds = static_cast<double>(tick_ - received_[i]) * h;
            if (scene_->pilot_sees_sockets && in.order->kind == OrderKind::Approach) {
                // Where the socket was at the start of the step, which is what `seconds` means.
                const Socket* s = socket(in.order->socket);
                const std::size_t v = s != nullptr ? vessel(s->owner) : vessels_.size();
                if (v < vessels_.size() && vessels_[v].present && vessels_[v].reported) {
                    const BodyState& owner = vessels_[v].body;
                    const Vec3 arm = rotate(owner.orientation, s->position);
                    track.position = owner.position + arm;
                    track.velocity = owner.velocity + cross(owner.angular_velocity, arm);
                    in.socket = &track;
                }
            }
        }
        short_of_[i] += pilots_[i]->advance(in, bodies_[i]).shortfall * h;
    }
}

void DockingSim::show_checker(bool with_claims) {
    frame_.tick = tick_;
    frame_.time = time();
    frame_.agents.resize(agents_.size());
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const Agent& a = agents_[i];
        AgentTruth& t = frame_.agents[i];
        t.body = bodies_[i];
        t.controlled = flies(a);
        t.latched_in = latched(a) ? a.docking.socket : no_id;
        t.committed = flies(a) && a.docking.command == DockingCommand::Approach ? a.docking.socket
                                                                                : no_id;
        t.push = latched(a) ? Vec3{} : push_[i];
        t.ready_claimed = with_claims && flies(a) && answers_[i].issued_tick + 1 == coordination_ &&
                          answers_[i].id == a.id && answers_[i].phase == Phase::ReadyToLatch;
        if (flies(a)) {
            for (const Vessel& v : vessels_) {
                if (!v.present) continue;
                outcomes_[i].nearest_vessel = std::min(
                    outcomes_[i].nearest_vessel, length(bodies_[i].position - v.body.position));
            }
        }
    }
    frame_.vessels.resize(vessels_.size());
    for (std::size_t v = 0; v < vessels_.size(); ++v) {
        frame_.vessels[v] = {vessels_[v].body, vessels_[v].present};
    }
    frame_.sockets = sockets_;
    checker_.add(frame_);
    if (scene_->record) scene_->record(frame_);
}

bool DockingSim::step() {
    if (finished_) return false;
    if (tick_ >= end_tick_) {
        show_checker(false);
        finished_ = true;
        return false;
    }
    const bool due = tick_ % ratio_ == 0;
    if (due) coordinate();
    show_checker(due && !silent_);
    if (due && scene_->done && !silent_ && scene_->done(*this)) {
        finished_ = true;
        return false;
    }
    const double h = 1.0 / static_cast<double>(scene_->physics_hz);
    // Drones first: they steer by what they see at the start of the step. A latched one needs its
    // owner at the end of it.
    std::vector<std::size_t> riders;
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        if (latched(agents_[i])) riders.push_back(i);
    }
    advance_drones(h);
    advance_vessels(h);
    for (const std::size_t i : riders) bodies_[i] = mounted(mounts_[i], i);
    ++tick_;
    return true;
}

void DockingSim::run() {
    while (step()) {}
}
void DockingSim::run_for(double seconds) {
    const std::uint64_t end =
        tick_ + static_cast<std::uint64_t>(std::llround(seconds * scene_->physics_hz));
    while (tick_ < end && step()) {}
}

std::uint64_t DockingSim::hash_state() const {
    std::uint64_t h = 0xCBF29CE484222325ULL;
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        mix(h, agents_[i].id);
        mix(h, static_cast<std::uint64_t>(agents_[i].state));
        mix(h, bodies_[i]);
    }
    for (const Vessel& v : vessels_) mix(h, v.body);
    if (coordinator_ != nullptr) mix(h, coordinator_->state_hash());
    return h;
}

DockingResult DockingSim::finish() {
    DockingResult r;
    r.scene = scene_->name;
    r.refused = committed_ticks_ == 0 && rejected_ticks_ > 0;
    r.problem = first_problem_;
    r.time = time();
    r.rejected_ticks = rejected_ticks_;
    r.drones = outcomes_;
    for (std::size_t i = 0; i < agents_.size(); ++i) r.drones[i].state = agents_[i].state;
    r.check = checker_.report();
    r.marks = marks_;
    r.log = log_;
    r.failures = failures_;
    r.order_hash = order_hash_;
    r.state_hash = hash_state();
    if (r.refused) return r;  // it never flew: there is nothing to judge
    if (rejected_ticks_ > 0) {
        r.failures.push_back({"orders", std::to_string(rejected_ticks_) +
                                            " ticks were rejected, the first: " +
                                            describe(first_problem_)});
    }
    if (r.conflicts() > scene_->conflicts_allowed) {
        r.failures.push_back({"conflict", std::to_string(r.conflicts()) +
                                              " ticks with UnavoidableConflict, allowed " +
                                              std::to_string(scene_->conflicts_allowed)});
    }
    for (std::size_t k = 0; k < script_at_.size(); ++k) {
        if (script_at_[k] < scene_->scripts[k].size()) {
            r.failures.push_back(
                {"host", "never came to: " + scene_->scripts[k][script_at_[k]].name});
        }
    }
    if (scene_->expect) scene_->expect(r, r.failures);
    return r;
}

std::string format_docking(const DockingResult& r, bool with_log) {
    std::string out;
    char line[320];
    std::snprintf(line, sizeof line, "%s: %s, %.2f s\n", r.scene.c_str(),
                  r.refused ? "REFUSED" : (r.passed() ? "ok" : "FAILED"), r.time);
    out += line;
    if (r.refused) {
        out += std::string("  every tick was rejected: ") + describe(r.problem) + "\n";
        return out;
    }
    for (const DroneOutcome& d : r.drones) {
        std::snprintf(line, sizeof line,
                      "  %llu: station %.2f, entry %.2f (%llu), ready %.2f, latched %.2f, granted "
                      "%.2f, let go %.2f, left %.2f; turned back %llu, conflicts %llu, tier %d, "
                      "nearest %.2f m; %s, %s\n",
                      static_cast<unsigned long long>(d.id), d.on_station, d.entered,
                      static_cast<unsigned long long>(d.entries), d.ready, d.latched, d.granted,
                      d.released, d.left, static_cast<unsigned long long>(d.turned_back),
                      static_cast<unsigned long long>(d.conflicts), d.worst_tier,
                      d.nearest_vessel, describe(d.phase), describe(d.reason));
        out += line;
    }
    out += format_docking_report(r.check);
    for (const Failure& f : r.failures) out += "  FAILED " + f.check + ": " + f.detail + "\n";
    if (with_log) {
        for (const std::string& l : r.log) out += "  " + l + "\n";
    }
    return out;
}

// --- Running a scene ---------------------------------------------------------------------------

flightweave::Limits docking_limits(const DockingScene& scene) {
    flightweave::Limits limits;
    limits.agents = static_cast<std::uint32_t>(scene.drones.size());
    limits.groups = static_cast<std::uint32_t>(scene.groups.size());
    limits.contacts = static_cast<std::uint32_t>(scene.vessels.size());
    limits.sockets = static_cast<std::uint32_t>(scene.sockets.size());
    limits.docking = scene.sockets.empty() ? 0 : limits.agents;
    return limits;
}

DockingResult fly_docking(const DockingScene& scene, Coordinator& coordinator) {
    DockingSim sim(scene, &coordinator);
    sim.run();
    return sim.finish();
}

DockingResult fly_docking(const DockingScene& scene) {
    CoreCoordinator core(scene.config, docking_limits(scene));
    core.enable_debug();
    return fly_docking(scene, core);
}

CutOffReport cut_off_everywhere(const DockingScene& scene, Coordinator& coordinator, Id drone,
                                double after, int stride,
                                const std::function<void(DockingSim&)>& disturb) {
    CutOffReport report;
    DockingSim sim(scene, &coordinator);
    const std::uint64_t ratio =
        static_cast<std::uint64_t>(std::max(scene.physics_hz / scene.coordination_hz, 1));
    std::uint64_t seen = 0;
    while (!sim.finished()) {
        const DroneOutcome& o = sim.outcome(drone);
        // The host has not been asked for this tick yet: this is what happens if it never is.
        if (sim.tick() % ratio == 0 && o.entered >= 0 && o.latched < 0 &&
            seen++ % static_cast<std::uint64_t>(std::max(stride, 1)) == 0) {
            DockingSim branch = sim.without_orders();
            if (disturb) disturb(branch);
            branch.run_for(after);
            const DockingReport& r = branch.checker().report();
            ++report.cuts;
            report.least_room = std::min(report.least_room, r.min_funnel_room);
            report.least_hull = std::min(report.least_hull, r.min_hull_gap);
            report.longest_inside = std::max(report.longest_inside, r.inside_time);
            if (r.broken(DockingRule::Funnel) + r.broken(DockingRule::Tilt) +
                    r.broken(DockingRule::OwnerGap) >
                0) {
                ++report.left_funnel;
            }
            if (r.broken(DockingRule::Hull) > 0) ++report.touched;
            if (!r.clean()) {
                if (report.broken == 0) {
                    report.worst = r;
                    report.worst_time = sim.time();
                }
                ++report.broken;
            }
        }
        sim.step();
    }
    report.flight = sim.finish();
    return report;
}

// --- assign() ------------------------------------------------------------------------------------

const flightweave::Match* Assignment::match(Id agent) const {
    for (const flightweave::Match& m : matches) {
        if (m.agent == agent) return &m;
    }
    return nullptr;
}
const flightweave::Seat* Assignment::seat(Id socket) const {
    for (const flightweave::Seat& s : seats) {
        if (s.socket == socket) return &s;
    }
    return nullptr;
}

Assignment ask_assign(DockingSim& sim, const flightweave::MatchPolicy& policy,
                      std::uint64_t shuffle) {
    DockingBuffers buffers;
    sim.describe_world(buffers, shuffle);
    const auto agents = static_cast<std::uint32_t>(buffers.base.agents.size());
    const auto sockets = static_cast<std::uint32_t>(buffers.sockets.size());
    std::vector<std::byte> scratch(flightweave::assign_bytes(agents, sockets));
    Assignment a;
    a.matches.resize(agents);
    a.seats.resize(sockets);
    const auto fresh = std::make_unique<flightweave::Memory>();
    const auto* core = dynamic_cast<const CoreCoordinator*>(sim.coordinator());
    a.result = flightweave::assign(buffers.base.snapshot, sim.scene().config,
                                   core != nullptr ? core->memory() : *fresh, policy, scratch,
                                   a.matches, a.seats);
    a.matches.resize(a.result.match_count);
    a.seats.resize(a.result.seat_count);
    return a;
}

// --- What this build can do ------------------------------------------------------------------------

namespace {

// The least there can be: a body, a socket on it, a drone far away that is told to go there.
DockingScene probe() {
    DockingScene s;
    s.name = "probe";
    s.duration = 0.1;
    VesselSpec v;
    v.id = 1;
    v.radius = 5;
    s.vessels.push_back(v);
    DroneSpec d;
    d.agent.id = 1;
    d.agent.position = {60, 0, 0};
    d.agent.proxy.radius = 2;
    d.agent.ability.max_speed = 10;
    d.agent.ability.max_acceleration = d.agent.ability.max_braking = 2;
    d.agent.ability.turn_rate = d.agent.ability.turn_acceleration = 0.3;
    d.agent.docking = {.socket = 1, .command = DockingCommand::Approach, .seeking = true};
    s.drones.push_back(d);
    Socket k;
    k.id = 1;
    k.owner = 1;
    k.position = {5, 0, 0};
    s.sockets.push_back(k);
    return s;
}

}  // namespace

bool step_takes_sockets() {
    const DockingScene scene = probe();
    return fly_docking(scene).problem != flightweave::Problem::NotImplemented;
}

bool assign_answers() {
    const DockingScene scene = probe();
    CoreCoordinator core(scene.config, docking_limits(scene));
    DockingSim sim(scene, &core);
    return ask_assign(sim).result.status != flightweave::AssignStatus::NotImplemented;
}

}  // namespace fwhost
