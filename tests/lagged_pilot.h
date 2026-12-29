// Test support: a pilot that is as slow as its Ability says.
//
// The reference pilot receives an order the instant it is issued and changes its thrust at
// once. This one flies a body whose Ability declares a command latency and a response time,
// and takes both in full:
//
//   command latency   an order takes hold `latency` seconds after it was issued, and is flown
//                     from there exactly as the reference pilot flies it from receipt. Until
//                     the first order has taken hold the body coasts.
//   response time     the thrust does not jump. The acceleration moves toward what the
//                     tracking loop asks for at a bounded rate: a swing across the whole
//                     range, from full acceleration to full braking, takes `response` seconds.
//
// The tracking loop is the reference pilot's with the feedforward made explicit and a gain
// that suits the thrust: demand = reference acceleration + gain * (reference velocity -
// velocity), 1 / response by default (the reference pilot's deadbeat loop is the same law
// with gain 1 / dt, which a thrust that needs several steps to swing cannot use). A Hold is
// flown with the reference pilot's own station-keeping demand. The body is only ever moved
// by the slewed acceleration, which stays inside Ability's limits at every step.
//
// It reports Saturated when the order itself asks for more than the body can do, not for
// the lag its Ability declares.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>

#include "flightweave/flightweave.h"
#include "flightweave_host/pilot.h"

namespace flight_test {

class LaggedPilot final : public fwhost::Pilot {
public:
    // `gain` (1/s) is the velocity loop; 0 means 1 / response (deadbeat without a response
    // time).
    LaggedPilot(double latency, double response, double gain = 0.0)
        : inner_(flightweave::reference), latency_(latency), response_(response), gain_(gain) {}

    std::unique_ptr<fwhost::Pilot> clone() const override {
        return std::make_unique<LaggedPilot>(*this);
    }

    fwhost::PilotOutput advance(const fwhost::PilotInput& input, fwhost::BodyState& body) override {
        using flightweave::Vec3;
        using flightweave::length;
        const double h = input.dt;
        // --- Orders on their way.
        if (input.order != nullptr && h > 0.0) {
            const auto age = static_cast<std::int64_t>(std::llround(input.seconds / h));
            if (queue_.empty() || queue_.back().order.issued_tick != input.order->issued_tick) {
                queue_.push_back({*input.order, step_ - age});
            }
        }
        const auto delay = h > 0.0 ? static_cast<std::int64_t>(std::llround(latency_ / h)) : 0;
        while (queue_.size() > 1 && step_ - queue_[1].issued_step >= delay) {
            queue_.pop_front();
        }
        const bool in_force = !queue_.empty() && step_ - queue_.front().issued_step >= delay;

        // --- What the tracking loop asks for.
        fwhost::PilotInput delayed = input;
        delayed.order = in_force ? &queue_.front().order : nullptr;
        delayed.seconds =
                in_force ? static_cast<double>(step_ - queue_.front().issued_step - delay) * h : 0.0;
        fwhost::BodyState probe = body;
        fwhost::PilotOutput wanted = inner_.advance(delayed, probe);
        const Vec3 rest = in_force ? queue_.front().order.rest_velocity : Vec3{};
        if (in_force && h > 0.0) {
            const flightweave::Guidance& order = queue_.front().order;
            const flightweave::Reference now =
                    flightweave::reference(order, input.coordination_dt, delayed.seconds);
            const flightweave::Reference next =
                    flightweave::reference(order, input.coordination_dt, delayed.seconds + h);
            if (next.thrust && !next.has_position && !now.has_position) {
                // The reference's own change over the step, and the error at its start.
                const Vec3 feedforward = (next.velocity - now.velocity) * (1.0 / h);
                const double gain =
                        gain_ > 0.0 ? gain_ : (response_ > 0.0 ? 1.0 / response_ : 1.0 / h);
                Vec3 demand = feedforward + (now.velocity - body.velocity) * std::min(gain, 1.0 / h);
                wanted.saturated = false;
                const double asked = length(feedforward);
                if (asked > 0.0) {
                    const double able = fwhost::attainable_acceleration(
                            input.ability, feedforward * (1.0 / asked), body.velocity - rest);
                    wanted.saturated = asked > able * (1.0 + 1e-9) + 1e-12;
                }
                const double size = length(demand);
                if (size > 0.0) {
                    double limit = fwhost::attainable_acceleration(
                            input.ability, demand * (1.0 / size), body.velocity - rest);
                    if (order.acceleration_cap > 0.0) {
                        limit = std::min(limit, order.acceleration_cap);
                    }
                    if (size > limit) {
                        demand = demand * (limit / size);
                    }
                }
                wanted.acceleration = demand;
            }
        }

        // --- The thrust swings toward it.
        const double range = input.ability.max_acceleration + input.ability.max_braking;
        const double most = response_ > 0.0 ? range / response_ * h : flightweave::infinity;
        const Vec3 change = wanted.acceleration - acceleration_;
        const double size = length(change);
        acceleration_ = size > most ? acceleration_ + change * (most / size) : wanted.acceleration;
        // Never outside what the body can do along the direction it now thrusts in.
        const double magnitude = length(acceleration_);
        if (magnitude > 0.0) {
            const double limit = fwhost::attainable_acceleration(
                    input.ability, acceleration_ * (1.0 / magnitude), body.velocity - rest);
            if (magnitude > limit) {
                acceleration_ = acceleration_ * (limit / magnitude);
            }
        }

        body.position = body.position + body.velocity * h + acceleration_ * (h * h / 2.0);
        body.velocity = body.velocity + acceleration_ * h;
        ++step_;

        fwhost::PilotOutput out = wanted;
        out.acceleration = acceleration_;
        out.saturated = wanted.saturated;
        return out;
    }

private:
    struct Pending {
        flightweave::Guidance order;
        std::int64_t issued_step = 0;
    };

    fwhost::ReferencePilot inner_;
    double latency_ = 0;
    double response_ = 0;
    double gain_ = 0;
    std::deque<Pending> queue_;
    std::int64_t step_ = 0;
    flightweave::Vec3 acceleration_{};
};

}  // namespace flight_test
