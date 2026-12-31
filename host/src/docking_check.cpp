#include "flightweave_host/docking_check.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include "flightweave_host/clearance.h"

namespace fwhost {

using flightweave::Quat;
using flightweave::Socket;
using flightweave::cross;
using flightweave::dot;
using flightweave::length;

namespace {

// A rotation as the images of the three axes: the columns of its matrix.
struct Axes {
    Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    Vec3 out(Vec3 v) const { return x * v.x + y * v.y + z * v.z; }  // body to reference
    Vec3 in(Vec3 v) const { return {dot(x, v), dot(y, v), dot(z, v)}; }  // and back
};

// From a quaternion of any length but zero.
Axes axes_of(const Quat& q) {
    const double n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    const double k = 2.0 / n;
    Axes a;
    a.x = {1 - k * (q.y * q.y + q.z * q.z), k * (q.x * q.y + q.w * q.z),
           k * (q.x * q.z - q.w * q.y)};
    a.y = {k * (q.x * q.y - q.w * q.z), 1 - k * (q.x * q.x + q.z * q.z),
           k * (q.y * q.z + q.w * q.x)};
    a.z = {k * (q.x * q.z + q.w * q.y), k * (q.y * q.z - q.w * q.x),
           1 - k * (q.x * q.x + q.y * q.y)};
    return a;
}

// The matrix a * b.
Axes product(const Axes& a, const Axes& b) { return {a.out(b.x), a.out(b.y), a.out(b.z)}; }

// The rotation, as a vector of its angle along its axis, that takes `from` to `to`; accurate for
// small angles, and all that is needed of large ones is that they are large.
Vec3 turn_between(const Axes& from, const Axes& to) {
    // Sum of the cross products: 2 sin(angle) * axis. Sum of the dot products: 1 + 2 cos(angle).
    const Vec3 s = (cross(from.x, to.x) + cross(from.y, to.y) + cross(from.z, to.z)) * 0.5;
    const double c = (dot(from.x, to.x) + dot(from.y, to.y) + dot(from.z, to.z) - 1.0) * 0.5;
    const double sine = length(s);
    const double angle = std::atan2(sine, c);
    if (sine > 1e-9) return s * (angle / sine);
    return c > 0 ? s : Vec3{angle, 0, 0};
}

// The state in the middle of a step of `h` seconds: the cubic through both ends, half the turn.
BodyState middle(const BodyState& a, const BodyState& b, double h) {
    BodyState m;
    m.position = (a.position + b.position) * 0.5 + (a.velocity - b.velocity) * (h / 8.0);
    m.velocity = (b.position - a.position) * (1.5 / h) - (a.velocity + b.velocity) * 0.25;
    // Two unit quaternions of neighbouring attitudes: the normalised mean is half way.
    const double same = a.orientation.w * b.orientation.w + a.orientation.x * b.orientation.x +
                                a.orientation.y * b.orientation.y +
                                a.orientation.z * b.orientation.z <
                            0
                            ? -1.0
                            : 1.0;
    m.orientation = {a.orientation.w + same * b.orientation.w,
                     a.orientation.x + same * b.orientation.x,
                     a.orientation.y + same * b.orientation.y,
                     a.orientation.z + same * b.orientation.z};
    m.angular_velocity = (a.angular_velocity + b.angular_velocity) * 0.5;
    return m;
}

double reach(const HullBox& box) { return length(box.center) + length(box.half); }

// How fast any point of a body, within `reach` of its origin, can be moving against the turning
// body `base`, m/s.
double relative_motion(const BodyState& body, double body_reach, const BodyState& base) {
    return length(body.velocity - base.velocity -
                  cross(base.angular_velocity, body.position - base.position)) +
           length(body.angular_velocity - base.angular_velocity) * body_reach;
}

const Socket* find(const std::vector<Socket>& sockets, Id id) {
    for (const Socket& s : sockets) {
        if (s.id == id) return &s;
    }
    return nullptr;
}

bool one_corridor(const Socket& a, const Socket& b) {
    return a.id == b.id || (a.corridor != no_id && a.corridor == b.corridor);
}

}  // namespace

const char* describe(DockingRule rule) {
    switch (rule) {
        case DockingRule::AgentGap: return "agent gap";
        case DockingRule::OwnerGap: return "vessel gap";
        case DockingRule::Funnel: return "funnel";
        case DockingRule::Tilt: return "tilt";
        case DockingRule::Closing: return "closing speed";
        case DockingRule::Hull: return "hull";
        case DockingRule::Ready: return "ready";
        case DockingRule::Corridor: return "corridor";
        case DockingRule::Limits: return "limits";
        case DockingRule::Continuity: return "continuity";
        case DockingRule::Release: return "release";
        case DockingRule::Latch: return "latch";
    }
    return "?";
}

std::uint64_t DockingReport::violations() const {
    std::uint64_t n = 0;
    for (const std::uint64_t c : count) n += c;
    return n;
}

ShoeError shoe_error(const BodyState& agent, Vec3 shoe, const BodyState& owner,
                     const Socket& socket) {
    const Axes body = axes_of(agent.orientation);
    const Axes base = axes_of(owner.orientation);
    const Vec3 arm = body.out(shoe);
    const Vec3 place = base.out(socket.position);
    const Vec3 out = base.out(socket.axis);
    const Vec3 from_centre = agent.position + arm - owner.position;
    const Vec3 off = from_centre - place;
    const Vec3 velocity = agent.velocity + cross(agent.angular_velocity, arm) - owner.velocity;
    ShoeError e;
    e.depth = dot(off, out);
    e.side = length(off - out * e.depth);
    e.position = length(off);
    e.speed = length(velocity - cross(owner.angular_velocity, place));
    e.angle = length(turn_between(product(base, axes_of(socket.orientation)), body));
    e.rate = length(agent.angular_velocity - owner.angular_velocity);
    e.closing = -dot(velocity - cross(owner.angular_velocity, from_centre), out);
    return e;
}

double box_separation(const BodyState& a, const HullBox& box_a, const BodyState& b,
                      const HullBox& box_b) {
    const Axes ra = axes_of(a.orientation);
    const Axes rb = axes_of(b.orientation);
    const Vec3 between =
        b.position + rb.out(box_b.center) - a.position - ra.out(box_a.center);
    double best = -flightweave::infinity;
    const auto along = [&](Vec3 n) {
        const double size = length(n);
        if (size < 1e-6) return;  // two edges in line: one of the faces has it
        n = n * (1.0 / size);
        const auto half = [&n](const Axes& r, Vec3 h) {
            return h.x * std::abs(dot(n, r.x)) + h.y * std::abs(dot(n, r.y)) +
                   h.z * std::abs(dot(n, r.z));
        };
        best = std::max(best,
                        std::abs(dot(n, between)) - half(ra, box_a.half) - half(rb, box_b.half));
    };
    const Vec3 fa[3] = {ra.x, ra.y, ra.z};
    const Vec3 fb[3] = {rb.x, rb.y, rb.z};
    for (const Vec3& n : fa) along(n);
    for (const Vec3& n : fb) along(n);
    for (const Vec3& u : fa) {
        for (const Vec3& v : fb) along(cross(u, v));
    }
    return best;
}

double box_sphere_gap(const BodyState& a, const HullBox& box, Vec3 center, double radius) {
    const Vec3 p = axes_of(a.orientation).in(center - a.position) - box.center;
    const Vec3 nearest{std::clamp(p.x, -box.half.x, box.half.x),
                       std::clamp(p.y, -box.half.y, box.half.y),
                       std::clamp(p.z, -box.half.z, box.half.z)};
    return length(p - nearest) - radius;
}

DockingChecker::DockingChecker(std::vector<CheckedAgent> agents,
                               std::vector<CheckedVessel> vessels, DockingCheckOptions options)
    : agents_(std::move(agents)),
      vessels_(std::move(vessels)),
      options_(options),
      caught_(agents_.size()),
      within_since_(agents_.size(), -1.0),
      within_socket_(agents_.size(), no_id) {}

std::size_t DockingChecker::vessel_index(Id id) const {
    std::size_t v = 0;
    while (v < vessels_.size() && vessels_[v].id != id) ++v;
    return v;
}

void DockingChecker::violate(DockingRule rule, const DockingFrame& frame, std::size_t agent,
                             Id other, double value, double limit, const char* what) {
    ++report_.count[static_cast<std::size_t>(rule)];
    if (report_.first.size() >= options_.keep) return;
    DockingViolation v;
    v.rule = rule;
    v.tick = frame.tick;
    v.time = frame.time;
    v.agent = agents_[agent].id;
    v.other = other;
    v.value = value;
    v.limit = limit;
    char text[256];
    std::snprintf(text, sizeof text, "%8.3f s  %-13s agent %llu, %llu: %s: %.6g, must keep %.6g",
                  frame.time, describe(rule), static_cast<unsigned long long>(v.agent),
                  static_cast<unsigned long long>(other), what, value, limit);
    v.text = text;
    report_.first.push_back(std::move(v));
}

// Called with every frame after the step that ended there has been judged. The entries of an agent
// at a vessel have been dropped by then if it kept the full gap over that step.
void DockingChecker::allow(const DockingFrame& frame) {
    const auto enter = [&](std::size_t agent, const Socket& socket) {
        const std::size_t vessel = vessel_index(socket.owner);
        if (vessel == vessels_.size()) return;
        std::erase_if(entries_, [&](const Entry& e) {  // sent in again after it was called back
            return e.agent == agent && e.socket.id == socket.id && e.called_back;
        });
        for (const Entry& e : entries_) {
            if (e.agent == agent && e.socket.id == socket.id) return;  // as it was then
        }
        entries_.push_back({agent, vessel, socket, false, 0});
    };
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const AgentTruth& a = frame.agents[i];
        if (a.latched_in != no_id) {
            // Only what it is latched in counts for the way out.
            std::erase_if(entries_, [i](const Entry& e) { return e.agent == i; });
            if (const Socket* s = find(frame.sockets, a.latched_in)) enter(i, *s);
        } else if (a.committed != no_id) {
            if (const Socket* s = find(frame.sockets, a.committed)) enter(i, *s);
        }
    }
}

void DockingChecker::check_ready(const DockingFrame& frame) {
    constexpr double rounding = 1e-7;
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        const AgentTruth& a = frame.agents[i];
        const Socket* socket = a.committed != no_id ? find(frame.sockets, a.committed) : nullptr;
        const std::size_t vessel = socket != nullptr ? vessel_index(socket->owner) : vessels_.size();
        const bool there = a.latched_in == no_id && vessel < vessels_.size() &&
                           frame.vessels[vessel].present;
        ShoeError e;
        bool within = false;
        if (there) {
            e = shoe_error(a.body, agents_[i].shoe, frame.vessels[vessel].body, *socket);
            const flightweave::CaptureTolerance& c = socket->capture;
            within = e.position <= c.position + rounding && e.speed <= c.speed + rounding &&
                     e.angle <= c.angle + rounding && e.rate <= c.rate + rounding;
        }
        if (!within || within_socket_[i] != a.committed) within_since_[i] = -1.0;
        within_socket_[i] = a.committed;
        if (within && within_since_[i] < 0) within_since_[i] = frame.time;

        if (!a.ready_claimed) continue;
        ++report_.ready_ticks;
        if (!there) {
            violate(DockingRule::Ready, frame, i, a.committed, 0, 1, "no such socket is there");
            continue;
        }
        report_.ready_position = std::max(report_.ready_position, e.position);
        report_.ready_speed = std::max(report_.ready_speed, e.speed);
        report_.ready_angle = std::max(report_.ready_angle, e.angle);
        report_.ready_rate = std::max(report_.ready_rate, e.rate);
        const flightweave::CaptureTolerance& c = socket->capture;
        const Id s = socket->id;
        if (e.position > c.position + rounding) {
            violate(DockingRule::Ready, frame, i, s, e.position, c.position, "position, m");
        }
        if (e.speed > c.speed + rounding) {
            violate(DockingRule::Ready, frame, i, s, e.speed, c.speed, "speed, m/s");
        }
        if (e.angle > c.angle + rounding) {
            violate(DockingRule::Ready, frame, i, s, e.angle, c.angle, "attitude, rad");
        }
        if (e.rate > c.rate + rounding) {
            violate(DockingRule::Ready, frame, i, s, e.rate, c.rate, "turn rate, rad/s");
        }
        if (within && frame.time - within_since_[i] < c.hold_time - 1e-9) {
            violate(DockingRule::Ready, frame, i, s, frame.time - within_since_[i], c.hold_time,
                    "held for, s");
        }
        if (socket->state != flightweave::SocketState::Open) {
            violate(DockingRule::Ready, frame, i, s, 0, 1, "the socket is shut");
        }
        for (std::size_t j = 0; j < agents_.size(); ++j) {
            if (frame.agents[j].latched_in == s) {
                violate(DockingRule::Ready, frame, i, s, 0, 1, "somebody is latched in it");
            }
        }
    }
}

void DockingChecker::check_motion(const DockingFrame& now, std::size_t i) {
    const AgentTruth& was = last_.agents[i];
    const BodyState& a = was.body;
    const BodyState& b = now.agents[i].body;
    const double h = now.time - last_.time;
    const CheckedAgent& spec = agents_[i];
    const Axes before = axes_of(a.orientation);
    const Axes after = axes_of(b.orientation);

    if (was.latched_in != no_id) {
        // It is part of its owner: in the owner's axes it moves only as the latch draws it in.
        const Socket* socket = find(last_.sockets, was.latched_in);
        const std::size_t v = socket != nullptr ? vessel_index(socket->owner) : vessels_.size();
        if (v == vessels_.size()) return;
        const BodyState& o0 = last_.vessels[v].body;
        const BodyState& o1 = now.vessels[v].body;
        const Axes r0 = axes_of(o0.orientation);
        const Axes r1 = axes_of(o1.orientation);
        const double moved = length(r1.in(b.position + after.out(spec.shoe) - o1.position) -
                                    r0.in(a.position + before.out(spec.shoe) - o0.position));
        const Axes in0{r0.in(before.x), r0.in(before.y), r0.in(before.z)};
        const Axes in1{r1.in(after.x), r1.in(after.y), r1.in(after.z)};
        const double turned = length(turn_between(in0, in1));
        if (moved > options_.latch_speed * h + options_.jump) {
            violate(DockingRule::Continuity, now, i, was.latched_in, moved, options_.latch_speed * h,
                    "moved in its latch, m");
        }
        if (turned > options_.latch_rate * h + options_.jump) {
            violate(DockingRule::Continuity, now, i, was.latched_in, turned,
                    options_.latch_rate * h, "turned in its latch, rad");
        }
        return;
    }

    const double slip = length(b.position - a.position - (a.velocity + b.velocity) * (h / 2.0));
    if (!(slip <= options_.jump)) {
        violate(DockingRule::Continuity, now, i, no_id, slip, options_.jump, "jumped, m");
    }
    const double twist = length(turn_between(before, after) -
                                (a.angular_velocity + b.angular_velocity) * (h / 2.0));
    if (!(twist <= options_.jump)) {
        violate(DockingRule::Continuity, now, i, no_id, twist, options_.jump, "jumped, rad");
    }
    if (!was.controlled) return;

    // Speed counts from rest or from a vessel, whichever is less: an agent flies relative to the
    // frame it belongs to, and that is one of these.
    double speed = length(b.velocity);
    for (std::size_t v = 0; v < vessels_.size(); ++v) {
        if (now.vessels[v].present) {
            speed = std::min(speed, length(b.velocity - now.vessels[v].body.velocity));
        }
    }
    const Vec3 thrust = (b.velocity - a.velocity) * (1.0 / h) - was.push;
    const double acceleration = length(thrust);
    const double rate = length(b.angular_velocity);
    const double turn_acceleration = length(b.angular_velocity - a.angular_velocity) / h;
    report_.max_speed = std::max(report_.max_speed, speed);
    report_.max_acceleration = std::max(report_.max_acceleration, acceleration);
    report_.max_turn_rate = std::max(report_.max_turn_rate, rate);
    report_.max_turn_acceleration = std::max(report_.max_turn_acceleration, turn_acceleration);
    const auto limit = [&](double value, double most, double slack, const char* what) {
        if (most > 0 && !(value <= most + slack)) {
            violate(DockingRule::Limits, now, i, no_id, value, most, what);
        }
    };
    limit(speed, spec.max_speed, options_.speed_slack, "speed, m/s");
    limit(acceleration,
          acceleration > 0 ? acceleration_limit(was, i, thrust * (1.0 / acceleration))
                           : spec.max_acceleration,
          options_.acceleration_slack, "acceleration, m/s^2");
    limit(rate, spec.max_turn_rate, options_.turn_rate_slack, "turn rate, rad/s");
    limit(turn_acceleration, spec.max_turn_acceleration, options_.turn_acceleration_slack,
          "turn acceleration, rad/s^2");
}

// Of the bases its motion may be measured against, rest and the vessels, the one that allows most.
double DockingChecker::acceleration_limit(const AgentTruth& was, std::size_t i,
                                          Vec3 direction) const {
    const CheckedAgent& spec = agents_[i];
    const double most = spec.max_acceleration;
    if (!(most > 0)) return 0;  // not checked
    double limit = 0;
    const auto against = [&](Vec3 base) {
        // Of the motions this near to the one it has, the one it brakes against most.
        const Vec3 motion = was.body.velocity - base - direction * options_.motion_slack;
        const double speed = length(motion);
        // Cosine, 1: straight against the motion.
        const double along = speed > 0 ? -dot(direction, motion) / speed : 1.0;
        if (along <= 0 || !(spec.max_braking > 0)) {
            limit = std::max(limit, most);
            return;
        }
        const double across = std::sqrt(std::max(0.0, 1.0 - along * along));
        limit = std::max(limit, 1.0 / std::hypot(along / spec.max_braking, across / most));
    };
    against({});
    for (const VesselTruth& v : last_.vessels) {
        if (v.present) against(v.body.velocity);
    }
    if (spec.has_axis_limits) {
        const Vec3 d = axes_of(was.body.orientation).in(direction);
        const double part[3] = {d.x, d.y, d.z};
        const double plus[3] = {spec.axis_positive.x, spec.axis_positive.y, spec.axis_positive.z};
        const double minus[3] = {spec.axis_negative.x, spec.axis_negative.y, spec.axis_negative.z};
        for (int k = 0; k < 3; ++k) {
            if (part[k] > 0) limit = std::min(limit, plus[k] / part[k]);
            if (part[k] < 0) limit = std::min(limit, minus[k] / -part[k]);
        }
    }
    return limit;
}

double DockingChecker::turning_gap(const DockingFrame& now, const Entry& entry) const {
    const AgentTruth& a = now.agents[entry.agent];
    const BodyState& o = now.vessels[entry.vessel].body;
    const Vec3 apart = a.body.position - o.position;
    const double distance = length(apart);
    const double closing =
        distance > 0 ? -dot(apart, a.body.velocity - o.velocity) / distance : 0.0;
    // A legal approach is no faster than this in here.
    const double speed =
        std::clamp(closing, 0.0, entry.socket.approach_speed + options_.closing_margin);
    const double most = agents_[entry.agent].max_acceleration;
    const double brake = most > 0 ? most : options_.closing_brake;
    const double gap = distance - agents_[entry.agent].radius - vessels_[entry.vessel].radius;
    return gap - speed * options_.call_back_reaction - speed * speed / (2.0 * brake);
}

bool DockingChecker::somebody_comes_by(const DockingFrame& now, std::size_t owner) const {
    const BodyState& o = now.vessels[owner].body;
    for (std::size_t k = 0; k < vessels_.size(); ++k) {
        if (k == owner || !now.vessels[k].present) continue;
        const Vec3 apart = now.vessels[k].body.position - o.position;
        const Vec3 motion = now.vessels[k].body.velocity - o.velocity;
        const double square = dot(motion, motion);
        if (square < options_.shelter_speed * options_.shelter_speed) continue;  // it stands there
        // When it is nearest, on the course it has.
        const double when =
            std::clamp(-dot(apart, motion) / square, 0.0, options_.shelter_time);
        if (length(apart + motion * when) <
            vessels_[owner].radius + vessels_[k].radius + options_.shelter_range) {
            return true;
        }
    }
    return false;
}

bool DockingChecker::still_coming_in(const DockingFrame& now, Entry& entry) const {
    const AgentTruth& a = now.agents[entry.agent];
    if (a.latched_in != no_id) return false;
    // The host still sends it there: allow() writes the entry afresh.
    if (a.committed == entry.socket.id && find(now.sockets, a.committed) != nullptr) return false;
    const BodyState& o = now.vessels[entry.vessel].body;
    if (!(dot(a.body.position - o.position, a.body.velocity - o.velocity) < 0)) {
        return false;  // it has turned
    }
    const bool shelters = somebody_comes_by(now, entry.vessel);
    if (entry.called_back && !shelters) return entry.nearest < options_.min_surface_gap;
    // Called back in this step, or it would be free to go in until this one.
    entry.nearest = turning_gap(now, entry);
    entry.called_back = shelters || entry.nearest < options_.min_surface_gap;  // else it can stop
    return entry.called_back;
}

void DockingChecker::check_vessel(const DockingFrame& now, std::size_t i, std::size_t v,
                                  std::vector<Entry>& inside) {
    const double h = now.time - last_.time;
    const BodyState& a0 = last_.agents[i].body;
    const BodyState& a1 = now.agents[i].body;
    const BodyState& o0 = last_.vessels[v].body;
    const BodyState& o1 = now.vessels[v].body;
    const auto swept = [&](const BodyState& b0, const BodyState& b1, double radius) {
        return swept_min_distance(a0.position - b0.position, a0.velocity - b0.velocity,
                                  a1.position - b1.position, a1.velocity - b1.velocity, h,
                                  options_.sweep_tolerance)
                   .distance -
               agents_[i].radius - radius;
    };
    const double to_vessel = swept(o0, o1, vessels_[v].radius);
    double gap = to_vessel;
    std::size_t nearest = agents_.size();  // the latched agent that is nearer than the vessel
    for (std::size_t j = 0; j < agents_.size(); ++j) {
        if (j == i || last_.agents[j].latched_in == no_id) continue;
        const Socket* s = find(last_.sockets, last_.agents[j].latched_in);
        if (s == nullptr || s->owner != vessels_[v].id) continue;
        const double g = swept(last_.agents[j].body, now.agents[j].body, agents_[j].radius);
        if (g < gap) {
            gap = g;
            nearest = j;
        }
    }
    const bool stranger = std::none_of(entries_.begin(), entries_.end(), [&](const Entry& e) {
        return e.agent == i && e.vessel == v;
    });
    if (stranger) {
        report_.min_vessel_gap = std::min(report_.min_vessel_gap, to_vessel);
        if (nearest < agents_.size()) report_.min_agent_gap = std::min(report_.min_agent_gap, gap);
    }
    if (gap >= options_.min_surface_gap) {
        std::erase_if(entries_, [&](Entry& e) {
            return e.agent == i && e.vessel == v && !still_coming_in(now, e);
        });
        return;
    }
    if (stranger) {
        const bool agent = nearest < agents_.size();
        violate(agent ? DockingRule::AgentGap : DockingRule::OwnerGap, now, i,
                agent ? agents_[nearest].id : vessels_[v].id, gap, options_.min_surface_gap,
                "surface gap, m, and no business there");
        return;
    }

    // One that was called back may go on in for as long as somebody comes by.
    for (Entry& e : entries_) {
        if (e.agent == i && e.vessel == v && e.called_back && somebody_comes_by(now, v)) {
            e.nearest = std::min(e.nearest, turning_gap(now, e));
        }
    }

    // Nearer than the full gap: is it on the approach of ONE of its sockets, all along the step?
    struct Judged {
        double room = flightweave::infinity;  // m, least
        double tilt = 0, tilt_over = -flightweave::infinity;
        double closing = 0, closing_over = -flightweave::infinity;
        bool legal() const { return room >= 0 && tilt_over <= 0 && closing_over <= 0; }
    };
    const BodyState at_agent[3] = {a0, middle(a0, a1, h), a1};
    const BodyState at_owner[3] = {o0, middle(o0, o1, h), o1};
    const Entry* chosen = nullptr;
    Judged best;
    for (const Entry& entry : entries_) {
        if (entry.agent != i || entry.vessel != v) continue;
        const Socket& s = entry.socket;
        Judged judged;
        for (int k = 0; k < 3; ++k) {
            const ShoeError e = shoe_error(at_agent[k], agents_[i].shoe, at_owner[k], s);
            const double depth = std::max(e.depth, 0.0);
            judged.room = std::min({judged.room, e.depth + s.capture.position,
                                    s.funnel_radius + s.funnel_slope * depth - e.side});
            judged.tilt = std::max(judged.tilt, e.angle);
            judged.tilt_over = std::max(
                judged.tilt_over, e.angle - s.capture.angle * (1.0 + std::min(depth, 1.0)));
            judged.closing = std::max(judged.closing, e.closing);
            judged.closing_over =
                std::max(judged.closing_over,
                         e.closing - options_.closing_margin -
                             std::min(s.approach_speed,
                                      std::sqrt(2.0 * options_.closing_brake * depth)));
        }
        const bool better = chosen == nullptr || (judged.legal() && !best.legal()) ||
                            (judged.legal() == best.legal() && judged.room > best.room);
        if (better) {
            chosen = &entry;
            best = judged;
        }
    }
    report_.min_funnel_room = std::min(report_.min_funnel_room, best.room);
    report_.max_tilt = std::max(report_.max_tilt, best.tilt);
    report_.max_closing = std::max(report_.max_closing, best.closing);
    report_.inside_time += h;
    const Id id = chosen->socket.id;
    if (chosen->called_back && gap < chosen->nearest) {
        violate(DockingRule::OwnerGap, now, i, vessels_[v].id, gap, chosen->nearest,
                "surface gap, m, and it was called back");
    }
    if (best.room < 0) {
        violate(DockingRule::Funnel, now, i, id, best.room, 0, "room left in the funnel, m");
    }
    if (best.tilt_over > 0) {
        violate(DockingRule::Tilt, now, i, id, best.tilt, best.tilt - best.tilt_over,
                "attitude error, rad");
    }
    if (best.closing_over > 0) {
        violate(DockingRule::Closing, now, i, id, best.closing, best.closing - best.closing_over,
                "closing, m/s");
    }
    for (const Entry& other : inside) {
        if (other.agent != i && one_corridor(other.socket, chosen->socket)) {
            violate(DockingRule::Corridor, now, i, agents_[other.agent].id, 2, 1,
                    "agents in one corridor");
        }
    }
    inside.push_back(*chosen);
}

void DockingChecker::check_hulls(const DockingFrame& now, std::size_t i) {
    const HullBox& hull = agents_[i].hull;
    if (!hull.present()) return;
    const double h = now.time - last_.time;
    const BodyState& a0 = last_.agents[i].body;
    const BodyState& a1 = now.agents[i].body;
    const double own = reach(hull);
    const auto against = [&](const BodyState& b0, const BodyState& b1, const HullBox* box,
                             double other, Id id) {
        // Whatever they do in the step, each instant is within half of it from one of its ends.
        const double drift =
            std::max(relative_motion(a0, own, b0), relative_motion(a1, own, b1)) * (h / 2.0);
        const double apart = std::min(length(a0.position - b0.position),
                                      length(a1.position - b1.position)) -
                             own - other - drift;
        if (apart > 2.0) return;
        const auto gap = [&](const BodyState& a, const BodyState& b) {
            return box != nullptr ? box_separation(a, hull, b, *box)
                                  : box_sphere_gap(a, hull, b.position, other);
        };
        const double least = std::min(gap(a0, b0), gap(a1, b1)) - drift;
        report_.min_hull_gap = std::min(report_.min_hull_gap, least);
        if (!(least > 0)) {
            violate(DockingRule::Hull, now, i, id, least, 0, "hulls touch, m");
        }
    };
    for (std::size_t v = 0; v < vessels_.size(); ++v) {
        if (!last_.vessels[v].present || !now.vessels[v].present) continue;
        const HullBox& box = vessels_[v].hull;
        against(last_.vessels[v].body, now.vessels[v].body, box.present() ? &box : nullptr,
                box.present() ? reach(box) : vessels_[v].radius, vessels_[v].id);
    }
    for (std::size_t j = 0; j < agents_.size(); ++j) {
        if (j == i || !agents_[j].hull.present()) continue;
        if (last_.agents[j].latched_in == no_id && j < i) continue;  // seen from the other one
        against(last_.agents[j].body, now.agents[j].body, &agents_[j].hull, reach(agents_[j].hull),
                agents_[j].id);
    }
}

void DockingChecker::check_release(const DockingFrame& now, std::size_t i) {
    const Id was = last_.agents[i].latched_in;
    if (was == no_id || now.agents[i].latched_in != no_id) return;
    const Socket* socket = find(last_.sockets, was);
    const std::size_t v = socket != nullptr ? vessel_index(socket->owner) : vessels_.size();
    if (v == vessels_.size()) return;
    const BodyState& b = now.agents[i].body;
    const BodyState& o = now.vessels[v].body;
    const double speed = length(b.velocity - o.velocity -
                                cross(o.angular_velocity, b.position - o.position));
    if (!(speed <= options_.release_speed)) {
        violate(DockingRule::Release, now, i, was, speed, options_.release_speed,
                "off the velocity of its place, m/s");
    }
    const double rate = length(b.angular_velocity - o.angular_velocity);
    if (!(rate <= options_.release_speed)) {
        violate(DockingRule::Release, now, i, was, rate, options_.release_speed,
                "off the turn rate of its owner, rad/s");
    }
}

void DockingChecker::check_latch(const DockingFrame& frame, std::size_t i) {
    const Id in = frame.agents[i].latched_in;
    Caught& c = caught_[i];
    if (in == no_id) {
        c.in = no_id;
        return;
    }
    const bool closes = c.in != in;
    if (closes) {
        const Socket* socket = find(frame.sockets, in);
        if (socket == nullptr || vessel_index(socket->owner) == vessels_.size()) {
            violate(DockingRule::Latch, frame, i, in, 0, 1, "no such socket is there");
            return;
        }
        c.in = in;
        c.socket = *socket;
        c.since = frame.time;
    }
    const VesselTruth& owner = frame.vessels[vessel_index(c.socket.owner)];
    const ShoeError e = shoe_error(frame.agents[i].body, agents_[i].shoe, owner.body, c.socket);
    if (closes) {
        c.position = e.position;
        c.angle = e.angle;
        if (!(e.position <= options_.latch_reach)) {
            violate(DockingRule::Latch, frame, i, in, e.position, options_.latch_reach,
                    "caught from too far off, m");
        }
    }
    const double held = frame.time - c.since;
    const double off = std::max(c.position - options_.latch_least_speed * held, 0.0);
    const double turned = std::max(c.angle - options_.latch_least_rate * held, 0.0);
    const auto keep = [&](double value, double most, const char* what) {
        if (!(value <= most + options_.seated)) {
            violate(DockingRule::Latch, frame, i, in, value, most, what);
        }
    };
    keep(e.position, off, "from its seat, m");
    keep(e.angle, turned, "turned from its seat, rad");
    // While it is drawn in it may move as fast as a latch draws; what is off the seat also moves
    // with the turning of the owner.
    const double drawing = off > 0 ? options_.latch_speed : 0.0;
    const double turning = turned > 0 ? options_.latch_rate : 0.0;
    const double arm = length(agents_[i].shoe);
    if (closes) return;  // the velocity it had when it was caught is its own
    keep(e.speed, drawing + turning * arm + length(owner.body.angular_velocity) * off,
         "against its seat, m/s");
    keep(e.rate, turning, "turning against its seat, rad/s");
}

void DockingChecker::check_step(const DockingFrame& now) {
    ++report_.steps;
    std::vector<Entry> inside;
    const double h = now.time - last_.time;
    for (std::size_t i = 0; i < agents_.size(); ++i) {
        check_motion(now, i);
        if (last_.agents[i].latched_in != no_id) continue;
        const BodyState& a0 = last_.agents[i].body;
        const BodyState& a1 = now.agents[i].body;
        for (std::size_t j = i + 1; j < agents_.size(); ++j) {
            if (last_.agents[j].latched_in != no_id) continue;  // with its owner, below
            const BodyState& b0 = last_.agents[j].body;
            const BodyState& b1 = now.agents[j].body;
            const double gap =
                swept_min_distance(a0.position - b0.position, a0.velocity - b0.velocity,
                                   a1.position - b1.position, a1.velocity - b1.velocity, h,
                                   options_.sweep_tolerance)
                    .distance -
                agents_[i].radius - agents_[j].radius;
            report_.min_agent_gap = std::min(report_.min_agent_gap, gap);
            if (gap < options_.min_surface_gap) {
                violate(DockingRule::AgentGap, now, i, agents_[j].id, gap,
                        options_.min_surface_gap, "surface gap, m");
            }
        }
        for (std::size_t v = 0; v < vessels_.size(); ++v) {
            if (last_.vessels[v].present && now.vessels[v].present) {
                check_vessel(now, i, v, inside);
            }
        }
        check_hulls(now, i);
    }
}

void DockingChecker::add(const DockingFrame& frame) {
    if (frame.agents.size() != agents_.size() || frame.vessels.size() != vessels_.size() ||
        (started_ && (frame.tick != last_.tick + 1 || !(frame.time > last_.time)))) {
        // Not a record of these bodies, or not the next instant of it: nothing can be vouched for.
        ++report_.count[static_cast<std::size_t>(DockingRule::Continuity)];
        return;
    }
    if (started_) {
        check_step(frame);
        for (std::size_t i = 0; i < agents_.size(); ++i) check_release(frame, i);
    }
    allow(frame);
    check_ready(frame);
    for (std::size_t i = 0; i < agents_.size(); ++i) check_latch(frame, i);
    last_ = frame;
    started_ = true;
}

void DockingChecker::rebase(Vec3 translation) {
    for (AgentTruth& a : last_.agents) a.body.position = a.body.position - translation;
    for (VesselTruth& v : last_.vessels) v.body.position = v.body.position - translation;
}

std::string format_docking_report(const DockingReport& r) {
    std::string out;
    char line[320];
    const auto add = [&](int) { out += line; };
    const double degrees = 180.0 / 3.14159265358979323846;
    add(std::snprintf(line, sizeof line, "  checker: %llu steps, %llu violations%s\n",
                      static_cast<unsigned long long>(r.steps),
                      static_cast<unsigned long long>(r.violations()), r.clean() ? "" : ":"));
    for (std::size_t k = 0; k < docking_rule_count; ++k) {
        if (r.count[k] == 0) continue;
        add(std::snprintf(line, sizeof line, "    %-13s %llu\n",
                          describe(static_cast<DockingRule>(k)),
                          static_cast<unsigned long long>(r.count[k])));
    }
    add(std::snprintf(line, sizeof line,
                      "  least gaps: agents %.3f m, vessels %.3f m, hulls %.3f m; nearer than the "
                      "full gap for %.2f s\n",
                      r.min_agent_gap, r.min_vessel_gap, r.min_hull_gap, r.inside_time));
    add(std::snprintf(line, sizeof line,
                      "  in the funnel: least room %.4f m, largest tilt %.3f deg, closing %.3f m/s\n",
                      r.min_funnel_room, r.max_tilt * degrees, r.max_closing));
    add(std::snprintf(line, sizeof line,
                      "  while ready (%llu ticks): %.1f mm, %.1f mm/s, %.3f deg, %.3f deg/s\n",
                      static_cast<unsigned long long>(r.ready_ticks), r.ready_position * 1e3,
                      r.ready_speed * 1e3, r.ready_angle * degrees, r.ready_rate * degrees));
    add(std::snprintf(line, sizeof line,
                      "  peaks: %.3f m/s, %.4f m/s^2, %.4f rad/s, %.4f rad/s^2\n", r.max_speed,
                      r.max_acceleration, r.max_turn_rate, r.max_turn_acceleration));
    for (const DockingViolation& v : r.first) out += "  " + v.text + "\n";
    return out;
}

}  // namespace fwhost
