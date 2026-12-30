// Module "validate": the public validate() of flightweave/validate.h and the checks of
// checks.h that step() shares with it. checks.h states what is reported, for what, and in
// which order; this file is the mechanics.
//
// Nothing here writes anything but the Validation it is given (and the order scratch of
// check_ids), allocates, or depends on the order of the input arrays.
#include "checks.h"

#include <bit>
#include <initializer_list>

#include "canonical.h"

namespace flightweave::detail {

namespace {

// --- Findings ---------------------------------------------------------------------------
//
// The problems of one entity, as a set. Collecting them before reporting is what makes a
// report mean "this entity has this kind of problem" however many of its fields show it, and
// gives the reports of one entity a fixed order (that of the enumeration).

constexpr unsigned bit_of(Problem problem) { return static_cast<unsigned>(problem); }
static_assert(bit_of(last_problem) < 64, "Problem must fit the findings mask");

constexpr bool is_nan(double value) {
    constexpr std::uint64_t mantissa = 0x000F'FFFF'FFFF'FFFFULL;
    return !is_finite(value) && (std::bit_cast<std::uint64_t>(value) & mantissa) != 0;
}

struct Findings {
    std::uint64_t mask = 0;

    constexpr void add(Problem problem) { mask |= std::uint64_t{1} << bit_of(problem); }
    constexpr void add_if(bool condition, Problem problem) {
        if (condition) {
            add(problem);
        }
    }
    constexpr bool has(Problem problem) const {
        return (mask & (std::uint64_t{1} << bit_of(problem))) != 0;
    }

    // `value` must lie between `low` and `high`; a bound is excluded when its flag is set.
    // NaN is NotFinite. An infinity is NotFinite too unless it is the closed upper bound
    // itself (the "infinity means no limit" fields). Anything else outside is `otherwise`.
    // A NaN bound (a dependent range whose other end is itself invalid) fails the comparison
    // and so reports `otherwise`.
    constexpr void range(double value, double low, double high, Problem otherwise,
                         bool low_excluded = false, bool high_excluded = false) {
        if (!is_finite(value)) {
            const bool allowed = !is_nan(value) && value > 0 && high == infinity &&
                                 !high_excluded;
            if (!allowed) {
                add(Problem::NotFinite);
                return;
            }
        }
        const bool above = low_excluded ? value > low : value >= low;
        const bool below = high_excluded ? value < high : value <= high;
        if (!(above && below)) {
            add(otherwise);
        }
    }
    // (0, max_magnitude]
    constexpr void positive(double value, Problem otherwise) {
        range(value, 0.0, max_magnitude, otherwise, true);
    }
    // [0, max_magnitude]
    constexpr void non_negative(double value, Problem otherwise) {
        range(value, 0.0, max_magnitude, otherwise);
    }
    // Finite and no larger than max_magnitude either way.
    constexpr void bounded(double value, Problem otherwise) {
        range(value, -max_magnitude, max_magnitude, otherwise);
    }
    constexpr void bounded(Vec3 value, Problem otherwise) {
        bounded(value.x, otherwise);
        bounded(value.y, otherwise);
        bounded(value.z, otherwise);
    }
    constexpr void finite(double value) { add_if(!is_finite(value), Problem::NotFinite); }
    constexpr void finite(Vec3 value) { add_if(!is_finite(value), Problem::NotFinite); }
    // Finite and of unit length to 1e-6.
    constexpr void unit(const Quat& value) {
        if (!is_finite(value)) {
            add(Problem::NotFinite);
        } else if (!is_unit(value)) {
            add(Problem::OrientationNotUnit);
        }
    }
};

void flush(Validation& out, const Findings& findings, Entity entity, Id id) {
    if (findings.mask == 0) {
        return;
    }
    for (unsigned bit = 1; bit <= bit_of(last_problem); ++bit) {
        if ((findings.mask & (std::uint64_t{1} << bit)) != 0) {
            report(out, static_cast<Problem>(bit), entity, id);
        }
    }
}

template <class Enum>
constexpr bool enumerator_at_most(Enum value, Enum last) {
    return static_cast<std::uint8_t>(value) <= static_cast<std::uint8_t>(last);
}

// --- Canonical traversal ----------------------------------------------------------------

// (id, input index) ordering: the order order_by_id produces, duplicates included.
template <class T>
constexpr bool before(std::span<const T> items, std::size_t a, std::size_t b) {
    return items[a].id < items[b].id || (items[a].id == items[b].id && a < b);
}

// Calls visit(item) for every item by ascending (id, input index).
//   - with `order` (one index per item, as order_by_id fills it): in that order;
//   - else, if the array already is in ascending id order: straight through;
//   - else, if `by_selection`: by repeated selection of the next smallest, O(n^2) and no
//     memory at all, which is what validate() without a workspace can afford;
//   - else in the order of the array, which is not ascending (Thoroughness::Bounded).
template <class T, class Visit>
void visit_ascending(std::span<const T> items, std::span<const std::uint32_t> order,
                     bool by_selection, Visit&& visit) {
    const std::size_t count = items.size();
    if (count == 0) {
        return;
    }
    if (order.size() == count) {
        for (const std::uint32_t index : order) {
            if (index < count) {  // never trust scratch with an array access
                visit(items[index]);
            }
        }
        return;
    }
    bool sorted = true;
    for (std::size_t k = 1; k < count && sorted; ++k) {
        sorted = items[k - 1].id <= items[k].id;
    }
    if (sorted || !by_selection) {
        for (const T& item : items) {
            visit(item);
        }
        return;
    }
    const std::size_t none = count;
    std::size_t last = none;
    for (std::size_t n = 0; n < count; ++n) {
        std::size_t best = none;
        for (std::size_t k = 0; k < count; ++k) {
            if (last != none && !before(items, last, k)) {
                continue;  // already visited (or `last` itself)
            }
            if (best == none || before(items, k, best)) {
                best = k;
            }
        }
        visit(items[best]);
        last = best;
    }
}

// Runs `check` (item -> Findings) over a kind in canonical order and reports per id.
// Entities that share an id (a rejected snapshot) are adjacent in that order; their findings
// are merged so that the reports stay distinct.
template <class T, class Check>
void check_kind(std::span<const T> items, std::span<const std::uint32_t> order,
                bool by_selection, Entity entity, Check&& check, Validation& out) {
    Findings pending;
    Id pending_id = no_id;
    bool open = false;
    visit_ascending(items, order, by_selection, [&](const T& item) {
        const Findings found = check(item);
        if (open && item.id == pending_id) {
            pending.mask |= found.mask;
            return;
        }
        if (open) {
            flush(out, pending, entity, pending_id);
        }
        pending = found;
        pending_id = item.id;
        open = true;
    });
    if (open) {
        flush(out, pending, entity, pending_id);
    }
}

// DuplicateId once per repeated id, ascending, then InvalidId once if no_id occurs. Without
// `by_selection` and without an order, equal ids are only found where they are neighbours
// in the array.
template <class T>
void check_kind_ids(std::span<const T> items, std::span<std::uint32_t> order, bool by_selection,
                    Entity entity, Validation& out) {
    if (order.size() == items.size() && !items.empty()) {
        order_by_id(items, order);
    }
    Id previous = no_id;
    bool have_previous = false;
    bool reported = false;
    bool invalid = false;
    visit_ascending(items, std::span<const std::uint32_t>{order}, by_selection,
                    [&](const T& item) {
        if (item.id == no_id) {
            invalid = true;
            return;
        }
        if (have_previous && item.id == previous) {
            if (!reported) {
                report(out, Problem::DuplicateId, entity, item.id);
                reported = true;
            }
            return;
        }
        previous = item.id;
        have_previous = true;
        reported = false;
    });
    if (invalid) {
        report(out, Problem::InvalidId, entity, no_id);
    }
}

// Whether a kind of `count` entities with no order scratch is walked by selection.
constexpr bool selects(std::size_t count, Thoroughness thoroughness) {
    return thoroughness == Thoroughness::Exact || count <= bounded_selection_limit;
}

// --- Clock and Memory -------------------------------------------------------------------

constexpr bool dt_is_valid(double dt) { return is_finite(dt) && dt > 0; }

// Whether a delay of `seconds` needs more whole coordination ticks than can be planned.
// planning_limits() takes ceil(seconds / dt - 1e-9), so that a delay of a whole number of
// ticks whose quotient rounds a hair above it (0.2 / 0.05) is that number of ticks; the same
// expression is compared here, and ceil(x) <= N exactly when x <= N, so the two agree.
constexpr bool latency_too_long(double seconds, double dt) {
    return seconds / dt - 1e-9 > static_cast<double>(max_latency_ticks);
}

// True if `memory` is one this build could have written: only then may it be read.
constexpr bool memory_is_readable(const Memory& memory) {
    return memory.version == memory_version && memory.agent_count <= max_agents &&
           memory.group_count <= max_groups && memory.dock_count <= max_agents;
}

Findings clock_findings(const Clock& clock, const Config& config, const Memory& previous) {
    Findings f;
    const bool dt_ok = dt_is_valid(clock.dt);
    if (!is_finite(clock.dt)) {
        f.add(Problem::NotFinite);
    } else if (!(clock.dt > 0)) {
        f.add(Problem::DtNotPositive);
    }
    if (!is_finite(clock.snapshot_age)) {
        f.add(Problem::NotFinite);
    } else if (clock.snapshot_age < 0) {
        f.add(Problem::SnapshotAgeInvalid);
    } else {
        // A NaN limit compares false here and is reported by check_config.
        f.add_if(clock.snapshot_age > config.safety.max_snapshot_age, Problem::SnapshotStale);
        f.add_if(dt_ok && latency_too_long(clock.snapshot_age, clock.dt),
                 Problem::LatencyTooLong);
    }
    if (memory_is_readable(previous) && previous.started) {
        f.add_if(dt_ok && clock.dt != previous.dt, Problem::DtChanged);
        f.add_if(clock.tick <= previous.tick, Problem::TickNotIncreasing);
        f.add_if(clock.seed != previous.seed, Problem::SeedChanged);
        f.add_if(clock.frame_revision != previous.frame_revision, Problem::FrameMismatch);
    }
    return f;
}

Findings memory_findings(const Memory& previous) {
    Findings f;
    f.add_if(!memory_is_readable(previous), Problem::MemoryVersionMismatch);
    return f;
}

// --- Config -----------------------------------------------------------------------------

Findings config_findings(const Config& config, double dt) {
    constexpr Problem bad = Problem::ConfigOutOfRange;
    constexpr bool open = true;
    Findings f;

    const Safety& s = config.safety;
    f.range(s.min_surface_gap, 0.0, 1e4, bad);
    f.range(s.tracking_tolerance, 0.0, 100.0, bad);
    f.range(s.speed_fraction, 0.0, 1.0, bad, open);
    f.range(s.acceleration_fraction, 0.0, 1.0, bad, open);
    f.range(s.contingency_brake_fraction, 0.0, 1.0, bad, open);
    f.range(s.arrival_brake_fraction, 0.0, s.contingency_brake_fraction, bad, open);
    f.add_if(s.order_grace_ticks > 16, bad);
    f.range(s.max_snapshot_age, 0.0, 10.0, bad);
    f.range(s.max_horizon, 1.0, 600.0, bad);
    f.range(s.traffic_dwell, 0.0, s.max_horizon, bad);
    f.range(s.uncontrolled_uncertainty, 0.0, 100.0, bad);
    f.range(s.hold_allowance_factor, 1.0, 4.0, bad);
    f.range(s.sweep_tolerance, 0.0, 1.0, bad, open);

    const Authority& a = config.authority;
    f.range(a.derate, 0.0, 1.0, bad, open, open);
    f.range(a.floor, 0.0, 1.0, bad, open);
    f.range(a.achieved_fraction, 0.0, 1.0, bad);
    f.range(a.recovery_delay, 0.0, 60.0, bad);
    f.range(a.recovery_rate, 1.0, 2.0, bad);

    const Selection& c = config.selection;
    f.range(c.comfort_margin, 0.0, 1e3, bad);
    f.range(c.closing_time_margin, 0.0, 10.0, bad);
    f.range(c.anticipation_min, 0.5, 60.0, bad);
    f.range(c.anticipation_max, c.anticipation_min, s.max_horizon, bad);
    f.range(c.anticipation_brake_fraction, 0.0, 1.0, bad, open);
    // [dt, 10]. With an invalid dt (reported on the clock) only the fixed end is checked.
    f.range(c.intent_time, dt_is_valid(dt) ? dt : 0.0, 10.0, bad);
    f.range(c.nudge_fraction, 0.0, 1.0, bad, open);
    f.range(c.priority_ratio, 1.0, 16.0, bad);
    f.range(c.weight_deviation, 0.0, 1e6, bad);
    f.range(c.weight_effort, 0.0, 1e6, bad);
    f.range(c.weight_change, 0.0, 1e6, bad);
    f.range(c.weight_comfort, 0.0, 1e6, bad);
    f.range(c.coast_deadband, 0.0, 10.0, bad);
    f.range(c.side_min_miss, 0.0, 10.0, bad);
    f.range(c.side_release_time, 0.0, 60.0, bad);

    const Routing& r = config.routing;
    f.range(r.lookahead_time, 1.0, 600.0, bad);
    f.range(r.detour_margin, 0.0, 1e3, bad);
    f.range(r.detour_release, 0.0, 1e3, bad);
    f.add_if(r.max_detour_passes < 1 || r.max_detour_passes > 8, bad);
    f.range(r.brake_leg_fraction, 0.0, 1.0, bad, open);
    f.range(r.static_speed_tolerance, 0.0, 10.0, bad);
    f.range(r.max_target_age, 0.0, 60.0, bad);

    const Progress& p = config.progress;
    f.range(p.progress_epsilon, 0.0, 1e3, bad, open);
    // Each in [0, 3600] and in ascending order: every one is bounded below by the one before.
    f.range(p.waiting_after, 0.0, 3600.0, bad);
    f.range(p.sidestep_after, p.waiting_after, 3600.0, bad);
    f.range(p.flip_after, p.sidestep_after, 3600.0, bad);
    f.range(p.blocked_after, p.flip_after, 3600.0, bad);
    f.range(p.flip_cooldown, 0.0, 3600.0, bad);
    f.range(p.sidestep_fraction, 0.0, 1.0, bad, open);

    const DockingPolicy& d = config.docking;
    f.range(d.staging_gap, 0.0, 1e3, bad);
    f.range(d.waiting_distance, 0.0, 1e3, bad);
    f.range(d.entry_position, 0.0, 10.0, bad, open);
    f.range(d.entry_speed, 0.0, 10.0, bad, open);
    f.range(d.entry_angle, 0.0, 0.1, bad, open);
    f.range(d.entry_rate, 0.0, 0.1, bad, open);
    f.range(d.approach_brake_fraction, 0.0, 1.0, bad, open);
    f.range(d.position_gain, 0.0, 10.0, bad, open);
    f.range(d.speed_gain, 0.0, 10.0, bad, open);
    f.range(d.pilot_uncertainty, 0.0, 1.0, bad);
    f.range(d.withdraw_speed, 0.0, 100.0, bad, open);
    f.range(d.latch_time, 0.0, 600.0, bad);
    f.range(d.turn_time, 0.0, 3600.0, bad);
    f.range(d.turn_share, 0.0, 1.0, bad, open);
    f.range(d.station_share, 0.0, 1.0, bad, open);
    f.range(d.release_margin, 0.0, 1e3, bad);
    return f;
}

// --- Entities ---------------------------------------------------------------------------

void style_findings(const Style& style, Findings& f) {
    constexpr Problem bad = Problem::StyleOutOfRange;
    constexpr bool open = true;
    // Not merely above zero: the flock terms divide by it (flock.cpp), and the reciprocal
    // of a denormal is infinite.
    f.range(style.spacing, min_spacing, 1e4, bad);
    f.range(style.neighbor_range, style.spacing, 1e5, bad);
    f.range(style.cohesion, 0.0, 1.0, bad);
    f.range(style.alignment, 0.0, 1.0, bad);
    f.range(style.separation, 0.0, 1.0, bad);
    f.range(style.stiffness, 0.2, 4.0, bad);
    f.range(style.rigidity, 0.0, 1.0, bad);
    f.range(style.cruise_speed, 0.0, infinity, bad, open);
    f.range(style.response_time, 0.1, 10.0, bad);
    f.range(style.variation, 0.0, 1.0, bad);
    // 0 <= berth_inner <= berth_outer <= 1e5
    f.range(style.berth_inner, 0.0, 1e5, bad);
    f.range(style.berth_outer, style.berth_inner, 1e5, bad);
}

// Radius and compound range of one body's proxy. `bad` is the owner's OutOfRange problem.
void proxy_findings(const Proxy& proxy, const Snapshot& world, Problem bad, Findings& f) {
    if (!is_finite(proxy.radius)) {
        f.add(Problem::NotFinite);
    } else if (!(proxy.radius > 0)) {
        f.add(Problem::RadiusNotPositive);
    } else if (proxy.radius > max_magnitude) {
        f.add(bad);
    }
    // first_sphere means nothing without spheres. 64-bit sum: the two fields cannot wrap.
    if (proxy.sphere_count > 0) {
        const std::uint64_t end =
                std::uint64_t{proxy.first_sphere} + std::uint64_t{proxy.sphere_count};
        f.add_if(end > world.proxy_spheres.size(), Problem::ProxyRangeInvalid);
        // `radius` bounds the whole body: every sphere of the range lies inside it. The
        // selection relies on that when it lets the bounding spheres speak for the body. A
        // sphere that is itself unusable is reported on its own.
        if (end <= world.proxy_spheres.size() && is_finite(proxy.radius) && proxy.radius > 0) {
            bool outside = false;
            for (std::uint64_t k = proxy.first_sphere; k < end; ++k) {
                const ProxySphere& sphere = world.proxy_spheres[static_cast<std::size_t>(k)];
                const double reach = length(sphere.center) + sphere.radius;
                if (is_finite(reach) && sphere.radius > 0 &&
                    reach > proxy.radius * (1.0 + 1e-9)) {
                    outside = true;
                }
            }
            f.add_if(outside, Problem::ProxyRangeInvalid);
        }
    }
}

Findings agent_findings(const Agent& agent, const Snapshot& world, double dt) {
    constexpr Problem bad = Problem::AgentOutOfRange;
    constexpr Problem bad_ability = Problem::AbilityOutOfRange;
    Findings f;

    const bool known_state = enumerator_at_most(agent.state, FlightState::Excluded);
    f.add_if(!known_state, bad);
    const bool active = agent.state == FlightState::Active;

    f.bounded(agent.position, bad);
    f.bounded(agent.velocity, bad);
    f.unit(agent.orientation);
    f.bounded(agent.angular_velocity, bad);
    proxy_findings(agent.proxy, world, bad, f);
    f.bounded(agent.control_point, bad);

    // An Active agent is planned for and needs real authority; the others are only predicted
    // and may leave their limits at zero.
    const Ability& ability = agent.ability;
    const bool strict = active;
    f.range(ability.max_speed, 0.0, max_magnitude, bad_ability, strict);
    f.range(ability.max_acceleration, 0.0, max_magnitude, bad_ability, strict);
    f.range(ability.max_braking, 0.0, max_magnitude, bad_ability, strict);
    const bool axis_strict = strict && ability.has_axis_limits;
    for (const Vec3& axis : {ability.axis_positive, ability.axis_negative}) {
        if (ability.has_axis_limits) {
            f.range(axis.x, 0.0, max_magnitude, bad_ability, axis_strict);
            f.range(axis.y, 0.0, max_magnitude, bad_ability, axis_strict);
            f.range(axis.z, 0.0, max_magnitude, bad_ability, axis_strict);
        } else {
            f.bounded(axis, bad_ability);  // unused, but still a number
        }
    }
    f.non_negative(ability.response_time, bad_ability);
    f.non_negative(ability.command_latency, bad_ability);
    f.range(ability.authority, 0.0, 1.0, bad_ability);
    f.non_negative(ability.turn_rate, bad_ability);
    f.non_negative(ability.turn_acceleration, bad_ability);
    f.add_if(!enumerator_at_most(agent.docking.command, DockingCommand::Withdraw),
             Problem::SocketOutOfRange);

    // Zero means "the group's"; anything else is divided by, like Style::spacing.
    f.non_negative(agent.spacing, bad);
    f.add_if(agent.spacing > 0.0 && agent.spacing < min_spacing, bad);
    f.bounded(agent.slot, bad);
    f.bounded(agent.destination, bad);

    const Feedback& feedback = agent.feedback;
    f.add_if(!enumerator_at_most(feedback.status, PilotStatus::NoControl), bad);
    f.bounded(feedback.achieved_acceleration, bad);
    f.non_negative(feedback.stopping_distance, bad);

    // Order delay of an agent that will be planned for. Only decided on numbers that are
    // valid themselves, and only when the snapshot age alone still fits: that case is
    // reported once, on the clock, instead of once per agent.
    const double age = world.clock.snapshot_age;
    if (active && dt_is_valid(dt) && is_finite(age) && age >= 0 &&
        is_finite(ability.command_latency) && ability.command_latency >= 0 &&
        !latency_too_long(age, dt)) {
        f.add_if(latency_too_long(ability.command_latency + age, dt), Problem::LatencyTooLong);
    }
    return f;
}

Findings group_findings(const Group& group, const Snapshot& world) {
    constexpr Problem bad = Problem::GroupOutOfRange;
    Findings f;

    f.add_if(!enumerator_at_most(group.mode, GroupMode::Escort), bad);

    const Frame& frame = group.frame;
    const bool known_anchor = frame.anchor_kind == Entity::None ||
                              frame.anchor_kind == Entity::Agent ||
                              frame.anchor_kind == Entity::Contact;
    f.add_if(!known_anchor, bad);
    // The track is the target only without an anchor and while the host vouches for it.
    // Otherwise its numbers are ignored by the solver and merely have to be numbers: a host
    // that says "no track" must not be rejected for the stale pose it left behind.
    const bool track_used = frame.anchor_kind == Entity::None && frame.valid;
    if (track_used) {
        f.bounded(frame.position, bad);
        f.bounded(frame.velocity, bad);
        f.bounded(frame.acceleration, bad);
        f.unit(frame.orientation);
        f.bounded(frame.angular_velocity, bad);
        f.non_negative(frame.age, bad);
    } else {
        f.finite(frame.position);
        f.finite(frame.velocity);
        f.finite(frame.acceleration);
        f.add_if(!is_finite(frame.orientation), Problem::NotFinite);
        f.finite(frame.angular_velocity);
        f.finite(frame.age);
    }

    if (group.waypoint_count > 0) {
        const std::uint64_t end =
                std::uint64_t{group.first_waypoint} + std::uint64_t{group.waypoint_count};
        f.add_if(end > world.waypoints.size(), Problem::WaypointRangeInvalid);
    }
    f.non_negative(group.standoff, bad);
    style_findings(group.style, f);
    f.positive(group.arrival.position_tolerance, bad);
    f.positive(group.arrival.speed_tolerance, bad);
    f.non_negative(group.arrival.hold_time, bad);
    return f;
}

Findings contact_findings(const Contact& contact, const Snapshot& world) {
    constexpr Problem bad = Problem::ContactOutOfRange;
    Findings f;
    f.add_if(!enumerator_at_most(contact.kind, ContactKind::Traffic), bad);
    f.bounded(contact.position, bad);
    f.bounded(contact.velocity, bad);
    f.unit(contact.orientation);
    f.bounded(contact.angular_velocity, bad);
    proxy_findings(contact.proxy, world, bad, f);
    f.non_negative(contact.margin, bad);
    f.non_negative(contact.age, bad);
    // Used for Traffic only, but the documented range is the same for both kinds.
    f.non_negative(contact.velocity_uncertainty, bad);
    f.non_negative(contact.acceleration_bound, bad);
    f.bounded(contact.acceleration, bad);
    f.bounded(contact.angular_acceleration, bad);
    return f;
}

Findings socket_findings(const Socket& socket) {
    constexpr Problem bad = Problem::SocketOutOfRange;
    constexpr bool open = true;
    Findings f;
    f.add_if(socket.owner_kind != Entity::Contact, bad);
    f.bounded(socket.position, bad);
    f.bounded(socket.axis, bad);
    if (is_finite(socket.axis)) {
        const double excess = length_squared(socket.axis) - 1.0;
        f.add_if(!(excess <= 2e-6 && excess >= -2e-6), bad);  // unit to 1e-6, as is_unit
    }
    f.unit(socket.orientation);
    f.add_if(!enumerator_at_most(socket.state, SocketState::Closed), bad);
    f.non_negative(socket.staging, bad);
    f.positive(socket.approach_speed, bad);
    f.range(socket.funnel_radius, 0.0, 1.0, bad, open);
    f.range(socket.funnel_slope, 0.0, 1.0, bad);
    f.non_negative(socket.motion_uncertainty, bad);
    // No deeper past the socket than the funnel is wide. If the radius itself is no number, that
    // is what is reported, and the bound here is the largest a radius may have.
    const double deepest = is_finite(socket.funnel_radius) ? socket.funnel_radius : 1.0;
    f.range(socket.capture.position, 0.0, deepest, bad, open);
    f.range(socket.capture.speed, 0.0, max_magnitude, bad, open);
    f.range(socket.capture.angle, 0.0, 0.1, bad, open);  // shoe_state() is exact enough to 0.2
    f.range(socket.capture.rate, 0.0, max_magnitude, bad, open);
    f.non_negative(socket.capture.hold_time, bad);
    return f;
}

bool is_locked(const Agent& agent) {
    return agent.state == FlightState::Excluded && agent.docking.socket != no_id;
}

// One SocketLockedTwice per socket that two locked agents name, by ascending socket id. By
// selection: one pass over the agents per socket in use, so it is only asked of a snapshot
// that Memory could hold.
void report_locked_twice(std::span<const Agent> agents, Validation& out) {
    if (agents.size() > max_agents) {
        return;  // TooManyAgents already
    }
    bool have_previous = false;
    Id previous = no_id;
    for (;;) {
        Id next = no_id;
        std::uint32_t count = 0;
        for (const Agent& agent : agents) {
            const Id socket = agent.docking.socket;
            if (!is_locked(agent) || (have_previous && socket <= previous)) {
                continue;
            }
            if (count == 0 || socket < next) {
                next = socket;
                count = 1;
            } else if (socket == next) {
                ++count;
            }
        }
        if (count == 0) {
            return;
        }
        if (count > 1) {
            report(out, Problem::SocketLockedTwice, Entity::Socket, next);
        }
        previous = next;
        have_previous = true;
    }
}

// FLIGHTWEAVE_STUB. Release B's step() is not written yet: a snapshot that uses it is refused,
// ahead of anything else, instead of being flown as if the sockets were not there. Remove this
// function and its call when step() reads sockets.
void refuse_docking(const Snapshot& world, Validation& out) {
    Id lowest = no_id;
    if (!world.sockets.empty()) {
        for (const Socket& socket : world.sockets) {
            lowest = socket.id < lowest ? socket.id : lowest;
        }
        report(out, Problem::NotImplemented, Entity::Socket, lowest);
        return;
    }
    bool used = false;
    for (const Agent& agent : world.agents) {
        if (agent.docking.command != DockingCommand::None || agent.docking.socket != no_id) {
            used = true;
            lowest = agent.id < lowest ? agent.id : lowest;
        }
    }
    if (used) {
        report(out, Problem::NotImplemented, Entity::Agent, lowest);
    }
}

Findings waypoint_findings(const Waypoint& waypoint) {
    constexpr Problem bad = Problem::WaypointOutOfRange;
    Findings f;
    f.bounded(waypoint.position, bad);
    f.range(waypoint.corridor_radius, 0.0, infinity, bad, true);
    f.range(waypoint.speed_cap, 0.0, infinity, bad, true);
    return f;
}

Findings proxy_sphere_findings(const ProxySphere& sphere) {
    // A sphere has no OutOfRange problem of its own; an unusable one is a bad proxy range.
    constexpr Problem bad = Problem::ProxyRangeInvalid;
    Findings f;
    f.bounded(sphere.center, bad);
    if (!is_finite(sphere.radius)) {
        f.add(Problem::NotFinite);
    } else if (!(sphere.radius > 0)) {
        f.add(Problem::RadiusNotPositive);
    } else if (sphere.radius > max_magnitude) {
        f.add(bad);
    }
    return f;
}

// --- Capacity ---------------------------------------------------------------------------

constexpr std::uint32_t saturate(std::size_t count) {
    constexpr std::size_t top = ~std::uint32_t{0};
    return count > top ? ~std::uint32_t{0} : static_cast<std::uint32_t>(count);
}

void fill_required(const Snapshot& world, const Memory& previous, Validation& out) {
    out.required = required_limits(world, previous);
    out.required_workspace_bytes = workspace_bytes(out.required);
    out.required_output = saturate(world.agents.size());
}

void report_capacity(const Snapshot& world, Validation& out) {
    if (world.agents.size() > max_agents) {
        report(out, Problem::TooManyAgents, Entity::Memory, no_id);
    }
    if (world.groups.size() > max_groups) {
        report(out, Problem::TooManyGroups, Entity::Memory, no_id);
    }
}

void report_storage(const Snapshot& world, const Workspace& scratch, std::size_t output_capacity,
                    const Limits& required, Validation& out) {
    if (!scratch.bound()) {
        report(out, Problem::WorkspaceUnbound, Entity::Workspace, no_id);
    } else {
        const Limits& bound = scratch.limits();
        if (bound.agents < required.agents || bound.groups < required.groups ||
            bound.contacts < required.contacts ||
            bound.proxy_spheres < required.proxy_spheres || bound.sockets < required.sockets ||
            bound.docking < required.docking) {
            report(out, Problem::WorkspaceTooSmall, Entity::Workspace, no_id);
        }
    }
    if (output_capacity < world.agents.size()) {
        report(out, Problem::OutputTooSmall, Entity::Output, no_id);
    }
}

}  // namespace

// --- checks.h ---------------------------------------------------------------------------

void report(Validation& out, Problem problem, Entity entity, Id id) {
    if (out.count < max_problems) {
        out.problems[out.count] = ProblemReport{problem, entity, id};
    }
    if (out.count != ~std::uint32_t{0}) {
        ++out.count;
    }
}

bool is_capacity_problem(Problem problem) {
    switch (problem) {
        case Problem::TooManyAgents:
        case Problem::TooManyGroups:
        case Problem::WorkspaceUnbound:
        case Problem::WorkspaceTooSmall:
        case Problem::OutputTooSmall:
            return true;
        default:
            return false;
    }
}

void check_clock(const Clock& clock, const Config& config, const Memory& previous,
                 Validation& out) {
    flush(out, clock_findings(clock, config, previous), Entity::Clock, no_id);
    flush(out, memory_findings(previous), Entity::Memory, no_id);
}

void check_config(const Config& config, double dt, Validation& out) {
    flush(out, config_findings(config, dt), Entity::Config, no_id);
}

void check_agent(const Agent& agent, const Snapshot& world, double dt, Validation& out) {
    flush(out, agent_findings(agent, world, dt), Entity::Agent, agent.id);
}

void check_group(const Group& group, const Snapshot& world, Validation& out) {
    flush(out, group_findings(group, world), Entity::Group, group.id);
}

void check_contact(const Contact& contact, const Snapshot& world, Validation& out) {
    flush(out, contact_findings(contact, world), Entity::Contact, contact.id);
}

void check_socket(const Socket& socket, Validation& out) {
    flush(out, socket_findings(socket), Entity::Socket, socket.id);
}

void check_waypoint(const Waypoint& waypoint, std::uint32_t index, Validation& out) {
    flush(out, waypoint_findings(waypoint), Entity::Waypoint, Id{index});
}

void check_proxy_sphere(const ProxySphere& sphere, std::uint32_t index, Validation& out) {
    flush(out, proxy_sphere_findings(sphere), Entity::ProxySphere, Id{index});
}

void check_style(const Style& style, Id group, Validation& out) {
    Findings f;
    style_findings(style, f);
    flush(out, f, Entity::Group, group);
}

void check_ids(const Snapshot& world, std::span<std::uint32_t> agent_order,
               std::span<std::uint32_t> group_order, std::span<std::uint32_t> contact_order,
               Validation& out, Thoroughness thoroughness,
               std::span<std::uint32_t> socket_order) {
    check_kind_ids(world.agents, agent_order, selects(world.agents.size(), thoroughness),
                   Entity::Agent, out);
    check_kind_ids(world.groups, group_order, selects(world.groups.size(), thoroughness),
                   Entity::Group, out);
    check_kind_ids(world.contacts, contact_order,
                   selects(world.contacts.size(), thoroughness), Entity::Contact, out);
    check_kind_ids(world.sockets, socket_order, selects(world.sockets.size(), thoroughness),
                   Entity::Socket, out);
}

Limits required_limits(const Snapshot& world, const Memory& previous) {
    Limits required;
    required.agents = saturate(world.agents.size());
    required.groups = saturate(world.groups.size());
    required.contacts = saturate(world.contacts.size());
    required.proxy_spheres = saturate(world.proxy_spheres.size());
    const bool readable = memory_is_readable(previous);
    if (readable && previous.agent_count > required.agents) {
        required.agents = previous.agent_count;
    }
    // Release B: who has something to do with a socket now, and who had.
    required.sockets = saturate(world.sockets.size());
    std::uint32_t docking = readable ? previous.dock_count : 0;
    for (const Agent& agent : world.agents) {
        // One that names a socket and has no command may just have been unlocked (dock.h).
        const bool names = agent.docking.socket != no_id && agent.state != FlightState::Excluded;
        if ((agent.docking.command != DockingCommand::None || names) &&
            docking < required.agents) {
            ++docking;
        }
    }
    required.docking = docking < required.agents ? docking : required.agents;
    return required;
}

void check_capacity(const Snapshot& world, const Memory& previous, Validation& out) {
    fill_required(world, previous, out);
    report_capacity(world, out);
}

void check_storage(const Snapshot& world, const Memory& previous, const Workspace& scratch,
                   std::size_t output_capacity, Validation& out) {
    fill_required(world, previous, out);
    report_storage(world, scratch, output_capacity, out.required, out);
}

void check_snapshot(const Snapshot& world, const Config& config, const Memory& previous,
                    const Workspace* scratch, std::size_t output_capacity,
                    std::span<std::uint32_t> agent_order, std::span<std::uint32_t> group_order,
                    std::span<std::uint32_t> contact_order, Validation& out,
                    Thoroughness thoroughness, std::span<std::uint32_t> socket_order) {
    const double dt = world.clock.dt;

    refuse_docking(world, out);  // FLIGHTWEAVE_STUB

    // 1 to 3: clock, config, memory.
    flush(out, clock_findings(world.clock, config, previous), Entity::Clock, no_id);
    flush(out, config_findings(config, dt), Entity::Config, no_id);
    flush(out, memory_findings(previous), Entity::Memory, no_id);

    // 4: capacity.
    fill_required(world, previous, out);
    report_capacity(world, out);
    if (scratch != nullptr) {
        report_storage(world, *scratch, output_capacity, out.required, out);
    }

    // 5: ids. This also puts the canonical order into the scratch spans.
    check_ids(world, agent_order, group_order, contact_order, out, thoroughness, socket_order);
    report_locked_twice(world.agents, out);

    // 6: entities by ascending id. A span that check_ids could not use is not used here.
    const auto usable = [](std::span<std::uint32_t> order, std::size_t count) {
        return order.size() == count ? std::span<const std::uint32_t>{order}
                                     : std::span<const std::uint32_t>{};
    };
    check_kind(world.agents, usable(agent_order, world.agents.size()),
               selects(world.agents.size(), thoroughness), Entity::Agent,
               [&](const Agent& agent) { return agent_findings(agent, world, dt); }, out);
    check_kind(world.groups, usable(group_order, world.groups.size()),
               selects(world.groups.size(), thoroughness), Entity::Group,
               [&](const Group& group) { return group_findings(group, world); }, out);
    check_kind(world.contacts, usable(contact_order, world.contacts.size()),
               selects(world.contacts.size(), thoroughness), Entity::Contact,
               [&](const Contact& contact) { return contact_findings(contact, world); }, out);
    check_kind(world.sockets, usable(socket_order, world.sockets.size()),
               selects(world.sockets.size(), thoroughness), Entity::Socket,
               [&](const Socket& socket) { return socket_findings(socket); }, out);

    // 7: the shared arrays by index. The id of a report is the index itself.
    for (std::size_t k = 0; k < world.waypoints.size(); ++k) {
        flush(out, waypoint_findings(world.waypoints[k]), Entity::Waypoint, Id{k});
    }
    for (std::size_t k = 0; k < world.proxy_spheres.size(); ++k) {
        flush(out, proxy_sphere_findings(world.proxy_spheres[k]), Entity::ProxySphere, Id{k});
    }
}

}  // namespace flightweave::detail

namespace flightweave {

// InvalidInput outranks CapacityExceeded. Only the first max_problems reports are kept; if
// more were counted and every kept one is a capacity problem, the rest are unknown and the
// answer is the more severe one.
TickStatus Validation::status() const {
    if (count == 0) {
        return TickStatus::Ok;
    }
    const std::size_t kept = count < max_problems ? count : max_problems;
    for (std::size_t k = 0; k < kept; ++k) {
        if (!detail::is_capacity_problem(problems[k].problem)) {
            return TickStatus::InvalidInput;
        }
    }
    return count > max_problems ? TickStatus::InvalidInput : TickStatus::CapacityExceeded;
}

// Runs check_clock, check_config, check_capacity, check_ids (without scratch) and the
// per-entity checks, in the canonical order validate.h documents.
Validation validate(const Snapshot& world, const Config& config, const Memory& previous) {
    Validation out;
    detail::check_snapshot(world, config, previous, nullptr, 0, {}, {}, {}, out);
    return out;
}

// The same, then check_storage.
Validation validate(const Snapshot& world, const Config& config, const Memory& previous,
                    const Workspace& scratch, std::size_t output_capacity) {
    Validation out;
    detail::check_snapshot(world, config, previous, &scratch, output_capacity, {}, {}, {}, out);
    return out;
}

}  // namespace flightweave
