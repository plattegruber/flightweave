// Art direction: how a group looks while it moves. Nothing here can weaken clearance, speed
// or acceleration limits; those are Config and Ability. Style only shapes the preferred
// velocity, and route, clearance and manoeuvre limits all outrank it.
#pragma once

#include "flightweave/math.h"

namespace flightweave {

// m. The smallest spacing accepted, for Style::spacing and for a positive Agent::spacing.
// The library divides by a spacing: below this the quotient of a large offset leaves the
// double range (a denormal spacing gave a NaN preference), and no body is this small.
inline constexpr double min_spacing = 1e-3;

// Ranges in brackets are checked by validate(); a value outside rejects the tick
// (Problem::StyleOutOfRange). "Cruise" below is the agent's cruise speed relative to its
// rest velocity: min(cruise_speed, Config speed fraction * Ability::max_speed, leg cap).
struct Style {
    // m [min_spacing, 1e4]. Preferred centre-to-centre distance between members. Agent::spacing, when
    // positive, replaces it for that agent. Values below the hard separation are legal but
    // can never be met; safety wins.
    double spacing = 12.0;
    // m [spacing, 1e5]. Members of the same group inside this range shape each other's
    // preferred velocity. Members of other groups never do; they are traffic.
    double neighbor_range = 30.0;
    // [0, 1]. Pull toward the centroid of those neighbours: up to cohesion * 0.25 * cruise.
    // A pull that separation cannot balance outside the hard spacing closes the school up
    // until clearance holds it apart; keep cohesion well below separation.
    double cohesion = 0.1;
    // [0, 1]. Pull toward their mean velocity: a preferred-velocity offset of
    // alignment * (mean neighbour velocity - own velocity), at most 0.25 * cruise.
    double alignment = 0.4;
    // [0, 1]. Push away from neighbours closer than `spacing`: up to separation * 0.25 * cruise.
    // This is style, not safety; safety does not depend on it.
    double separation = 0.5;
    // 1/s [0.2, 4]. Formation stiffness: how hard a member closes on its slot or berth.
    // Near the slot the closing speed is stiffness * distance, so 1/stiffness is the settle
    // time constant. Far away the arrival brake curve of Config takes over.
    double stiffness = 0.8;
    // [0, 1]. Share of the flock terms (cohesion, alignment, separation) that is removed:
    // 0 is a school, 1 is a rigid formation that only tracks slots.
    double rigidity = 0.3;
    // m/s (0, infinity]. Speed cap relative to the group frame. infinity leaves the cap to
    // Ability::max_speed. It caps the speed a member prefers; a member that has to avoid
    // something may fly faster, up to its Ability's planning speed, and its orders then
    // carry that speed as Guidance::speed_cap.
    double cruise_speed = infinity;
    // s [0.1, 10]. Time constant with which a member closes a velocity error. Larger is
    // lazier and smoother. It shapes requests only; attainable acceleration still limits them.
    double response_time = 1.0;
    // [0, 1]. Size of the persistent per-agent differences, derived from (seed, id) alone:
    // cruise speed down to -6 %, response time +-20 %, spacing +-15 %, detour margin up to
    // +25 %, and a transit lane offset of up to spacing / 4. 0 makes all members identical.
    // There is no per-tick randomness at any setting.
    double variation = 0.5;
    // m, 0 <= berth_inner <= berth_outer <= 1e5. Variation and the flock terms fade smoothly
    // from full strength at berth_outer from the slot to nothing at berth_inner.
    double berth_inner = 15.0;
    double berth_outer = 60.0;

    constexpr bool operator==(const Style&) const = default;

    // A school: visible spread, individual differences, soft slots.
    static constexpr Style loose() { return {}; }
    // A drill formation: members track slots, with almost no individual differences.
    static constexpr Style precise() {
        Style s;
        s.neighbor_range = 20.0;
        s.cohesion = 0.0;
        s.alignment = 0.2;
        s.separation = 0.2;
        s.stiffness = 2.0;
        s.rigidity = 1.0;
        s.response_time = 0.5;
        s.variation = 0.1;
        s.berth_inner = 5.0;
        s.berth_outer = 20.0;
        return s;
    }
};

}  // namespace flightweave
