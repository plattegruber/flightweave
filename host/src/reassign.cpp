#include "flightweave_host/reassign.h"

namespace fwhost {

using flightweave::dot;
using flightweave::length;

BerthExchange::BerthExchange(Simulator& simulator, BerthExchangeOptions options)
    : simulator_(&simulator),
      options_(options),
      seen_(simulator.recording().coordination.size()),
      last_change_(simulator.scenario().agents.size(), -1e9) {}

std::size_t BerthExchange::update() {
    Simulator& sim = *simulator_;
    const Recording& recording = sim.recording();
    if (recording.coordination.size() == seen_ || recording.coordination.empty()) {
        return 0;
    }
    seen_ = recording.coordination.size();
    // A copy: the orders of this tick are judged against the berths as they change below.
    const std::vector<OrderRecord> orders = recording.coordination.back().orders;
    const std::vector<BodyState>& bodies = sim.bodies();
    const std::vector<AgentSpec>& specs = sim.scenario().agents;
    const std::size_t count = specs.size();
    const double now = sim.time();
    const auto parked = [&](std::size_t k) {
        return specs[k].controlled &&
               length(bodies[k].position - specs[k].finish) <= options_.parked_distance &&
               length(bodies[k].velocity) < options_.parked_speed;
    };
    std::size_t changed = 0;
    for (std::size_t i = 0; i < count && i < orders.size(); ++i) {
        const OrderRecord& order = orders[i];
        if (!order.fresh || order.status != flightweave::Status::Blocked || !order.host_assist ||
            order.limiting_kind != flightweave::Entity::Agent) {
            continue;
        }
        if (now - last_change_[i] < options_.quiet_time) {
            continue;
        }
        const std::size_t holder = find_agent(sim.scenario(), order.limiting_id);
        if (holder == count || holder == i || specs[holder].grouped != specs[i].grouped ||
            !parked(holder) || now - last_change_[holder] < options_.quiet_time) {
            continue;
        }
        const Vec3 far = specs[i].finish;
        sim.set_finish(i, specs[holder].finish);
        last_change_[i] = now;
        ++exchanges_;
        ++changed;
        std::size_t mover = holder;
        for (std::size_t hop = 0; hop < count; ++hop) {
            // The first parked agent on the mover's straight line to the far berth.
            const Vec3 from = bodies[mover].position;
            const Vec3 run = far - from;
            const double run2 = dot(run, run);
            std::size_t hit = count;
            double first = 2.0;
            for (std::size_t k = 0; k < count; ++k) {
                if (k == mover || k == i || !parked(k) || now - last_change_[k] < options_.quiet_time) {
                    continue;
                }
                const Vec3 rel = bodies[k].position - from;
                double t = run2 > 0.0 ? dot(rel, run) / run2 : 0.0;
                t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
                const Vec3 off = rel - run * t;
                const double reach = specs[mover].radius + specs[k].radius + options_.corridor_pad;
                if (dot(off, off) < reach * reach && t < first) {
                    first = t;
                    hit = k;
                }
            }
            if (hit == count || specs[hit].grouped != specs[mover].grouped) {
                break;
            }
            const Vec3 vacated = specs[hit].finish;
            sim.set_finish(mover, vacated);
            last_change_[mover] = now;
            ++changed;
            mover = hit;
        }
        sim.set_finish(mover, far);
        last_change_[mover] = now;
        ++changed;
    }
    moved_ += changed;
    return changed;
}

}  // namespace fwhost
