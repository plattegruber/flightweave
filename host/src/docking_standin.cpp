// The stand-in of docking.h: enough of a library to exercise the host, and no more.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "flightweave_host/docking.h"

namespace fwhost {

using flightweave::Agent;
using flightweave::Contact;
using flightweave::DockingCommand;
using flightweave::FlightState;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Phase;
using flightweave::Quat;
using flightweave::Reason;
using flightweave::Socket;
using flightweave::SocketState;
using flightweave::Status;
using flightweave::cross;
using flightweave::dot;
using flightweave::length;
using flightweave::rotate;

namespace {

Vec3 no_longer_than(Vec3 v, double most) {
    const double size = length(v);
    return size > most ? v * (most / size) : v;
}

// Where along the axis a body origin is `distance` from the owner's centre; `seat` its place when
// docked, both in the owner's axes.
double depth_at(Vec3 seat, Vec3 axis, double distance) {
    const double b = dot(seat, axis);
    const double square = b * b - dot(seat, seat) + distance * distance;
    return square > 0 ? std::max(std::sqrt(square) - b, 0.0) : 0.0;
}

}  // namespace

StandinDocking::StandinDocking(StandinDockingOptions options) : options_(options) {}

StandinDocking::Record& StandinDocking::record(Id agent) {
    for (Record& r : records_) {
        if (r.agent == agent) return r;
    }
    records_.push_back({agent, no_id, 0, 0, 0});
    return records_.back();
}

TickOutput StandinDocking::step(const flightweave::Snapshot& world) {
    const double dt = world.clock.dt;
    output_.assign(world.agents.size(), {});
    for (const Agent& a : world.agents) static_cast<void>(record(a.id));

    const auto socket_of = [&](Id id) -> const Socket* {
        for (const Socket& s : world.sockets) {
            if (s.id == id) return &s;
        }
        return nullptr;
    };
    const auto contact_of = [&](Id id) -> const Contact* {
        for (const Contact& c : world.contacts) {
            if (c.id == id) return &c;
        }
        return nullptr;
    };
    // Is somebody else in a corridor of this owner?
    const auto busy = [&](Id self, Id owner) {
        for (const Record& r : records_) {
            if (r.agent == self || r.inside == 0) continue;
            const Socket* s = socket_of(r.socket);
            if (s != nullptr && s->owner == owner) return true;
        }
        return false;
    };

    TickOutput out;
    out.committed = true;
    out.result.status = flightweave::TickStatus::Ok;
    out.result.committed = true;
    out.result.tick = world.clock.tick;
    out.result.guidance_count = static_cast<std::uint32_t>(world.agents.size());

    for (std::size_t i = 0; i < world.agents.size(); ++i) {
        const Agent& a = world.agents[i];
        Guidance& g = output_[i];
        Record& mine = record(a.id);
        g.id = a.id;
        g.issued_tick = world.clock.tick;
        g.valid_until_tick = world.clock.tick + 1 + options_.grace_ticks;
        g.control_point = a.control_point;
        const Socket* s = socket_of(a.docking.socket);
        const Contact* owner = s != nullptr ? contact_of(s->owner) : nullptr;

        if (a.state != FlightState::Active) {
            g.reason = Reason::NotGuided;
            mine = {a.id, a.docking.socket, 0, 0, 0};
            if (a.state == FlightState::Excluded && owner != nullptr &&
                a.docking.command == DockingCommand::Withdraw && !busy(a.id, owner->id)) {
                g.phase = Phase::ReadyToRelease;
                g.reason = Reason::None;
                mine.inside = 1;  // the way out is its own from now on
            }
            continue;
        }

        const double most = std::min(a.ability.max_acceleration, a.ability.max_braking);
        g.status = Status::Valid;
        g.kind = OrderKind::Velocity;
        g.phase = Phase::Transit;
        g.velocity = a.velocity;
        g.commit_time = dt;
        g.acceleration_cap = most;
        g.fallback_brake = 0.75 * most;
        // Comes to `velocity`, itself accelerating at `ahead`, in about half a second.
        const auto toward = [&](Vec3 velocity, Vec3 ahead) {
            g.acceleration = no_longer_than((velocity - a.velocity) * 2.0 + ahead, 0.9 * most);
        };
        if (s == nullptr || owner == nullptr) {
            toward({}, {});
            continue;
        }

        const Vec3 w = owner->angular_velocity;
        const Vec3 centre = owner->position;
        const Vec3 rest = owner->velocity;
        g.rest_velocity = rest;
        const Vec3 seat = s->position - rotate(s->orientation, a.control_point);  // owner axes
        const double full = std::max(owner->proxy.radius, length(seat) + a.proxy.radius);
        const double clear = full + a.proxy.radius + 1.25 + owner->margin;
        const double station = depth_at(seat, s->axis, clear - 1.25 + options_.staging_gap);
        const Vec3 out_axis = rotate(owner->orientation, s->axis);
        const Quat docked = owner->orientation * s->orientation;
        const Vec3 r = a.position - centre;
        const bool wants_in = a.docking.command == DockingCommand::Approach;
        const auto spin = [&](Vec3 arm) { return cross(w, arm); };

        // The shoe, measured.
        const Vec3 arm = rotate(a.orientation, a.control_point);
        const Vec3 place = rotate(owner->orientation, s->position);
        const Vec3 off = r + arm - place;
        const double angle = length(rotation_between(docked, a.orientation));
        const double turning = length(a.angular_velocity - w);
        const double slip = length(a.velocity + cross(a.angular_velocity, arm) - rest -
                                   spin(place));

        g.has_orientation = true;
        g.orientation = docked;
        g.angular_velocity = w;
        g.socket = s->id;

        // --- In or out of the corridor.
        if (mine.inside != 0 && mine.socket != s->id) mine.inside = 0;
        if (mine.inside != 0 && !wants_in && length(r) >= clear) mine.inside = 0;
        const Vec3 staging = rotate(owner->orientation, seat + s->axis * station);
        const Vec3 to_staging = staging - r;
        const Vec3 at_staging = rest + spin(staging);
        const bool open = s->state == SocketState::Open;
        if (wants_in && mine.inside == 0 && open && length(to_staging) < 0.25 &&
            length(a.velocity - at_staging) < 0.10 && angle < 0.0174 && turning < 0.0174 &&
            !busy(a.id, owner->id)) {
            mine = {a.id, s->id, 1, 0, 0};
        }

        if (mine.inside == 0) {
            mine.has_since = 0;
            if (!wants_in) {
                toward(rest, {});
            } else {
                const double d = length(to_staging);
                const double speed =
                    std::min({options_.cruise_speed, 0.8 * d, std::sqrt(2 * 0.4 * most * d)});
                toward(at_staging + (d > 0 ? to_staging * (speed / d) : Vec3{}),
                       cross(w, spin(staging)));
                g.phase = d < 0.5 ? Phase::Align : Phase::Staging;
                g.reason = d < 0.5 ? Reason::Aligning : Reason::None;
            }
            g.speed_cap = length(a.velocity - rest) + most * dt + options_.cruise_speed;
            continue;
        }

        // --- In it. Along the axis by the body origin, so that a turn of the body is no force.
        const double depth = dot(r - rotate(owner->orientation, seat), out_axis);
        double closing = 0;   // m/s
        double braking = 0;   // m/s^2, rate of change of the speed along the axis, outward
        if (wants_in && open) {
            const double left = std::max(depth, 0.0);
            closing = std::min({s->approach_speed, std::sqrt(2 * 0.3 * most * left), left});
            if (closing < s->approach_speed) braking = std::min(closing, 0.3 * most);
            g.phase = Phase::FinalApproach;
        } else {
            closing = -options_.withdraw_speed;
            g.phase = Phase::Withdraw;
            g.reason = Reason::Withdrawing;
        }
        const Vec3 on_axis = rotate(owner->orientation, seat) + out_axis * depth;
        const Vec3 wanted = rest + spin(on_axis) - out_axis * closing + (on_axis - r);
        const Vec3 along = a.velocity - rest - spin(r);
        g.kind = OrderKind::Approach;
        g.position = a.position;
        toward(wanted, cross(w, spin(r)) + 2.0 * cross(w, along) + out_axis * braking);

        // The way out: coast along with the owner, then outward, leading its turn.
        const Vec3 r1 = r + (a.velocity - rest) * dt + g.acceleration * (dt * dt / 2);
        const Vec3 v1 = a.velocity - rest + g.acceleration * dt;
        const double coast = dt * options_.grace_ticks;
        g.coast_acceleration = cross(w, spin(r1));
        const Vec3 r2 = r1 + v1 * coast + g.coast_acceleration * (coast * coast / 2);
        const Vec3 v2 = v1 + g.coast_acceleration * coast;
        const Vec3 along2 = v2 - spin(r2);
        const Vec3 n2 = rotate(rotation(w * (dt + coast)), out_axis);
        const double u = dot(along2, n2);
        const double way = depth_at(seat, s->axis, clear + 0.3) - depth - u * (dt + coast);
        const double pull = std::min(options_.retreat, 0.7 * most);
        if (way > 0) {
            const double t = (-u + std::sqrt(u * u + 2 * pull * way)) / pull;
            g.retreat_acceleration =
                no_longer_than(cross(w, spin(r2)) + 2.0 * cross(w, along2) + n2 * pull +
                                   cross(w, n2) * (0.6 * pull * t),
                               g.fallback_brake);
            g.retreat_time = t;
        }
        g.target_position = centre + place;
        g.target_velocity = rest + spin(place);
        g.target_acceleration = cross(w, spin(place));
        g.target_offset = s->position;
        g.position_tolerance = s->capture.position;
        g.velocity_tolerance = s->capture.speed;
        g.speed_cap = length(a.velocity - rest) + most * dt + 2.0;

        // Ready: all four at once, for long enough.
        const bool within = wants_in && open && length(off) <= s->capture.position &&
                            slip <= s->capture.speed && angle <= s->capture.angle &&
                            turning <= s->capture.rate;
        if (within && mine.has_since == 0) {
            mine.has_since = 1;
            mine.within_since = world.clock.tick;
        } else if (!within) {
            mine.has_since = 0;
        }
        if (within && static_cast<double>(world.clock.tick - mine.within_since) * dt >=
                          s->capture.hold_time - 1e-9) {
            g.phase = Phase::ReadyToLatch;
        }
    }
    out.orders = output_;
    return out;
}

std::vector<std::byte> StandinDocking::save() const {
    std::vector<std::byte> bytes(records_.size() * sizeof(Record));
    if (!bytes.empty()) std::memcpy(bytes.data(), records_.data(), bytes.size());
    return bytes;
}

bool StandinDocking::restore(std::span<const std::byte> state) {
    if (state.size() % sizeof(Record) != 0) return false;
    records_.resize(state.size() / sizeof(Record));
    if (!state.empty()) std::memcpy(records_.data(), state.data(), state.size());
    return true;
}

std::uint64_t StandinDocking::state_hash() const {
    std::uint64_t h = 0xCBF29CE484222325ULL;
    for (const Record& r : records_) {
        for (const std::uint64_t v : {r.agent, r.socket, r.inside, r.has_since, r.within_since}) {
            h = (h ^ v) * 0x100000001B3ULL;
            h ^= h >> 29;
        }
    }
    return h;
}

}  // namespace fwhost
