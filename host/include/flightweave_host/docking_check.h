// The independent checker of docking flights (docs/design-b.md, section 12).
//
// It sees what really happened, 60 times a second: where every body was, how it was turned and
// how fast it moved and turned; the sockets as the host had them; and what the host had decided
// about each agent (committed, latched, let go). It takes no word of the library for anything but
// one claim, "ready to latch", and that one it measures. It shares no code with the core's
// checks: the sweep is the host's own (clearance.h), rotations are matrices written in
// docking_check.cpp, and of the public headers it uses the data and the algebra of vectors.
//
// WHAT IS LEGAL. Bodies keep `min_surface_gap` between their bounding spheres, all of them, all the
// time. One pair may come closer in one way: an agent and the owner of a socket the host has
// committed it to, by that socket's own approach. So for every physics step and every flying agent:
//
//   AgentGap    the gap to every other flying agent, and to every agent latched at ANOTHER body, is
//               at least min_surface_gap (swept, clearance.h).
//   OwnerGap    the gap to every vessel, and to the spheres of the agents latched at it, is at
//               least min_surface_gap; OR the step was a legal approach to ONE socket of that
//               vessel to which the agent is committed, or has been since it was last at the full
//               gap from it. A step is legal when at its two ends and in its middle
//   Funnel        the shoe is in the funnel of that socket: depth >= -capture.position, and off
//                 the axis by at most funnel_radius + funnel_slope * max(depth, 0);
//   Tilt          the attitude is off the docked one by at most
//                 capture.angle * (1 + min(max(depth, 0), 1 m) / 1 m);
//   Closing       the shoe comes down the axis no faster than
//                 min(approach_speed, sqrt(2 * closing_brake * max(depth, 0))) + closing_margin.
//               A step that is neither is reported under the rules it broke; under OwnerGap when
//               the agent had no business there at all. The socket is taken as it was when the
//               agent last was at the full gap: one that is moved or taken away while somebody is
//               in front of it does not make the way out illegal.
//               A body does not stop on the spot: an agent that is called back while it is coming in,
//               just outside the full gap, keeps the right to that approach until it has turned and
//               is out (the product owner's decision, docs/design-b.md section 15). It may come no
//               nearer than it needs to stop: from where it was called back, call_back_reaction at
//               its closing speed and the brake after that. Everything below still holds for it.
//               While another vessel or body comes by, one that is called back may also go on in, and
//               wait in its corridor until that has passed (likewise). A body comes by when the
//               course it has takes it within shelter_range of the owner in the next shelter_time.
//               Once it has passed, the agent stops as if it were called back then, and leaves.
//               One that is out and has turned has lost the right to go in again.
//   Hull        the hull of a flying agent (a box) never touches a vessel's hull (a box, or its
//               sphere) nor another agent's: separating axes at both ends of the step, less the
//               way the two can have moved against each other in half of it.
//   Ready       at every tick on which the library says ReadyToLatch, and for hold_time before it
//               without a break, all four capture tolerances hold for the true shoe against the
//               true socket, spin included; the socket is there, open, and nobody is latched in it.
//   Corridor    of two agents that are nearer to a vessel than the full gap, no two are there for
//               the same socket or for sockets that share a corridor.
//   Limits      speed (relative to rest or to a vessel), acceleration, turn rate and turn
//               acceleration as realised, recomputed from consecutive states. More than
//               max_acceleration, up to max_braking, only against the motion relative to rest or to
//               a vessel; and within the body-axis box, where there is one.
//   Continuity  no body jumps, in place or in attitude: neither in flight, nor when it is latched
//               (a latch draws it in), nor while it is latched.
//   Release     a body that is let go has the velocity of the place it was latched at: V + w x r,
//               and turns with its owner.
//   Latch       a latched body goes to the seat of the socket it is latched IN, and stays there: it is
//               caught within latch_reach of it; from then on what it is off by, in place and in
//               attitude, falls by at least latch_least_speed and latch_least_rate until it is
//               seated; and it has the velocity and the turn rate of its seat, but for the drawing
//               in. The socket is taken as it was when the latch closed.
//
// The checker must be able to fail: tests/test_docking_check.cpp plants a fault for every rule.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "flightweave/docking.h"
#include "flightweave_host/pilot.h"

namespace fwhost {

using flightweave::Id;
using flightweave::no_id;

// --- What it is told about the bodies ------------------------------------------------------

// A box fixed to a body, for contact. half == 0: no box.
struct HullBox {
    Vec3 half{};    // m, half extents along the body axes
    Vec3 center{};  // m, body axes, from the body origin
    bool present() const { return half.x > 0 && half.y > 0 && half.z > 0; }
};

struct CheckedAgent {
    Id id = no_id;
    double radius = 0;  // m, bounding sphere about the body origin
    HullBox hull{};
    Vec3 shoe{};        // m, body axes: the control point
    double max_speed = 0;             // m/s; 0: not checked, this one and those below
    double max_acceleration = 0;      // m/s^2, in any direction
    double max_braking = 0;           // m/s^2, against the motion; 0: no more than the above
    bool has_axis_limits = false;     // the box of flightweave::Ability, body axes, m/s^2
    Vec3 axis_positive{};
    Vec3 axis_negative{};
    double max_turn_rate = 0;         // rad/s
    double max_turn_acceleration = 0;  // rad/s^2
};

struct CheckedVessel {
    Id id = no_id;
    double radius = 0;  // m, bounding sphere
    HullBox hull{};     // absent: the hull is the sphere
};

// --- What it is shown, once per physics tick -------------------------------------------------

struct AgentTruth {
    // At this tick.
    BodyState body{};
    // What the host has decided, in force from this tick on.
    bool controlled = true;   // false: nobody steers it; Limits are not checked
    Id latched_in = no_id;    // the socket it is latched in; no_id: it flies
    Id committed = no_id;     // the socket it is sent to (DockingCommand::Approach)
    Vec3 push{};              // m/s^2, what the scene pushes it with over the next step
    // The library's answer to the state of THIS tick was ReadyToLatch (coordination ticks only).
    bool ready_claimed = false;
};

struct VesselTruth {
    BodyState body{};
    bool present = true;
};

struct DockingFrame {
    std::uint64_t tick = 0;
    double time = 0;  // s
    std::vector<AgentTruth> agents;    // parallel to the CheckedAgents
    std::vector<VesselTruth> vessels;  // parallel to the CheckedVessels
    std::vector<flightweave::Socket> sockets;  // as they really are at this tick
};

// --- What it says ----------------------------------------------------------------------------

enum class DockingRule : std::uint8_t {
    AgentGap,
    OwnerGap,
    Funnel,
    Tilt,
    Closing,
    Hull,
    Ready,
    Corridor,
    Limits,
    Continuity,
    Release,
    Latch,
};
inline constexpr std::size_t docking_rule_count = 12;
const char* describe(DockingRule rule);

struct DockingViolation {
    DockingRule rule = DockingRule::AgentGap;
    std::uint64_t tick = 0;  // the end of the step it happened in
    double time = 0;         // s
    Id agent = no_id;
    Id other = no_id;        // the other agent, the vessel or the socket
    double value = 0;        // what was measured ...
    double limit = 0;        // ... and what it had to keep
    std::string text;
};

struct DockingCheckOptions {
    double min_surface_gap = 1.0;  // m
    double closing_margin = 0.10;  // m/s
    double closing_brake = 1.0;    // m/s^2
    // s, from the host's word to a brake that acts: a decision tick, the longest latency and thrust
    // lag that the scenes fly.
    double call_back_reaction = 0.5;
    double shelter_time = 60;    // s
    double shelter_speed = 0.1;  // m/s, relative to the owner: slower than this it stands there
    double shelter_range = 15;   // m, between the bounding spheres of the owner and the body
    double sweep_tolerance = 1e-4;  // m, see clearance.h
    // What the realised motion may miss a limit by: rounding for the reference host; a body whose
    // jets follow a setpoint needs a little more for the last two.
    double speed_slack = 1e-6;              // m/s
    double acceleration_slack = 1e-6;       // m/s^2
    // What counts as braking depends on the motion, and a pilot goes by the one it set out to have:
    // jets leave the body off it, by 2 mm/s at most in the flights of the example.
    double motion_slack = 0.005;            // m/s
    double turn_rate_slack = 1e-9;          // rad/s
    double turn_acceleration_slack = 1e-6;  // rad/s^2
    // A latch draws the body into the seat no faster than this.
    double latch_speed = 0.10;  // m/s
    double latch_rate = 0.05;   // rad/s
    // It draws at least this fast: what a latched body may be off by shrinks like that from what it
    // was off by when it was caught.
    double latch_least_speed = 0.02;  // m/s
    double latch_least_rate = 0.015;  // rad/s
    double latch_reach = 3.0;         // m: nothing further from its socket can be caught
    double seated = 1e-3;             // m, rad, m/s and rad/s: as good as in its seat
    double jump = 1e-5;          // m, and rad: what integration may leave between two ticks
    double release_speed = 1e-9;  // m/s, and rad/s
    std::size_t keep = 32;  // violations written out; all are counted
};

struct DockingReport {
    std::array<std::uint64_t, docking_rule_count> count{};
    std::vector<DockingViolation> first;  // the first DockingCheckOptions::keep of them
    std::uint64_t steps = 0;
    std::uint64_t ready_ticks = 0;  // claims that were measured

    // Extremes, whether a rule was broken or not. infinity / 0 when there was nothing to measure.
    double min_agent_gap = flightweave::infinity;  // m, two flying agents, or one latched elsewhere
    double min_vessel_gap = flightweave::infinity;  // m, sphere gap to vessels it was NOT docking at
    double min_hull_gap = flightweave::infinity;    // m, lower bound, after the motion allowance
    double min_funnel_room = flightweave::infinity;  // m, over the steps inside the full gap
    double max_tilt = 0;        // rad, over the same
    double max_closing = 0;     // m/s, over the same
    double max_speed = 0;       // m/s, as rule Limits counts it
    double max_acceleration = 0;       // m/s^2, the scene's push taken off
    double max_turn_rate = 0;          // rad/s
    double max_turn_acceleration = 0;  // rad/s^2
    double inside_time = 0;     // s, agent-seconds nearer to a vessel than the full gap
    // Over the ticks on which ready was claimed.
    double ready_position = 0, ready_speed = 0, ready_angle = 0, ready_rate = 0;

    std::uint64_t violations() const;
    bool clean() const { return violations() == 0; }
    std::uint64_t broken(DockingRule rule) const { return count[static_cast<std::size_t>(rule)]; }
};
// Several lines: the counts, the extremes, the first violations.
std::string format_docking_report(const DockingReport& report);

// A shoe against a socket, on the truth.
struct ShoeError {
    double depth = 0;     // m, along the axis, outward
    double side = 0;      // m, off it
    double position = 0;  // m, straight
    double speed = 0;     // m/s, of the two points, spin included
    double angle = 0;     // rad
    double rate = 0;      // rad/s
    double closing = 0;   // m/s, down the axis, as somebody who turns with the owner sees it
};
ShoeError shoe_error(const BodyState& agent, Vec3 shoe, const BodyState& owner,
                     const flightweave::Socket& socket);

// Separation of two boxes over their 15 separating axes: > 0 a lower bound of their distance, <= 0
// they overlap. And the exact distance of a box from a sphere, <= 0 when they touch.
double box_separation(const BodyState& a, const HullBox& box_a, const BodyState& b,
                      const HullBox& box_b);
double box_sphere_gap(const BodyState& a, const HullBox& box, Vec3 center, double radius);

class DockingChecker {
public:
    DockingChecker() = default;
    DockingChecker(std::vector<CheckedAgent> agents, std::vector<CheckedVessel> vessels,
                   DockingCheckOptions options = {});

    // Frames of consecutive physics ticks, in order.
    void add(const DockingFrame& frame);
    const DockingReport& report() const { return report_; }
    // Starts the report afresh and keeps what it knows about who may be where: for a flight that
    // branches off this one.
    void clear_report() { report_ = {}; }
    // The host moved the reference origin: new position = old position - translation.
    void rebase(Vec3 translation);

private:
    struct Entry {  // a socket somebody was committed to, as it was then
        std::size_t agent = 0;
        std::size_t vessel = 0;
        flightweave::Socket socket{};
        bool called_back = false;  // just outside the full gap, and not out again yet
        double nearest = 0;        // m, the gap it may not go below then
    };
    // True while the entry outlives the full gap: its agent was called back and has not turned yet.
    bool still_coming_in(const DockingFrame& now, Entry& entry) const;
    // A vessel or body other than the owner comes near the owner soon.
    bool somebody_comes_by(const DockingFrame& now, std::size_t owner) const;
    // The gap an agent of that entry needs to turn in, called back in this frame.
    double turning_gap(const DockingFrame& now, const Entry& entry) const;
    // Sets down what the host allows from `frame` on: entries_ as described at WHAT IS LEGAL.
    void allow(const DockingFrame& frame);
    void check_ready(const DockingFrame& frame);
    void check_step(const DockingFrame& now);
    void check_motion(const DockingFrame& now, std::size_t agent);
    void check_vessel(const DockingFrame& now, std::size_t agent, std::size_t vessel,
                      std::vector<Entry>& inside);
    void check_hulls(const DockingFrame& now, std::size_t agent);
    void check_release(const DockingFrame& now, std::size_t agent);
    void check_latch(const DockingFrame& frame, std::size_t agent);
    // The acceleration, reference axes, is one this body has in the state it was in.
    double acceleration_limit(const AgentTruth& was, std::size_t agent, Vec3 direction) const;
    void violate(DockingRule rule, const DockingFrame& frame, std::size_t agent, Id other,
                 double value, double limit, const char* what);
    std::size_t vessel_index(Id id) const;

    std::vector<CheckedAgent> agents_;
    std::vector<CheckedVessel> vessels_;
    DockingCheckOptions options_;
    DockingReport report_;
    bool started_ = false;
    DockingFrame last_;
    std::vector<Entry> entries_;
    struct Caught {  // a latch that has closed
        Id in = no_id;
        flightweave::Socket socket{};
        double since = 0;     // s
        double position = 0;  // m, off then
        double angle = 0;     // rad, likewise
    };
    std::vector<Caught> caught_;
    // Since when all four tolerances have held against the socket it is sent to; < 0: they do not.
    std::vector<double> within_since_;
    std::vector<Id> within_socket_;
};

}  // namespace fwhost
