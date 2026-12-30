// Internal, release B. Module "approach": one agent in one corridor. What it would like to do,
// whether it may go in, which candidate it flies, and the order for it.
//
// Every order starts from the REALISED state, like release A's, and is one constant acceleration
// for one period. There is no nominal trajectory to fall behind.
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "flightweave/guidance.h"
#include "model.h"
#include "retreat.h"

namespace flightweave::detail {

// The body where the candidate's own commit begins, after the orders in flight (path.h,
// commit_start), and the owner at that time.
struct ApproachHead {
    Vec3 position{};                    // m
    Vec3 velocity{};                    // m/s
    RigidState owner{};
    Vec3 arm{};                         // m, R Q c at that time
    std::array<Vec3, max_latency_ticks> in_flight{};  // m/s^2
    std::uint32_t in_flight_count = 0;
    double lead = 0;                    // s, in_flight_count * dt
};
ApproachHead approach_head(const World& world, const DockView& dock);

// The acceleration it would like, in the turning frame of the owner. `speed` > 0: in, at most
// that fast; 0: stay where it is; < 0: out, at -speed. With r the shoe from the centre, x its
// velocity relative to V + w x r (both for the attitude it is meant to have, b + arm), xi, e_side
// as in socket.h, and B = approach_brake_fraction * planning acceleration, G =
// min(speed_gain, 1 / (2 dt)), k = min(position_gain, G / 2), g =
//   B / k: in    u = min(speed, sqrt(2 B xi + g^2) - g)      (k xi for xi < 0)
//         uff = u B / (u + g) if u < speed and xi > 0, else 0
//   else  u = speed, uff = 0
//   a = G (-u N - k e_side - x) + uff N                              control
//       + 2 w x x + w x (w x r) - w x (w x arm)                      what turning costs
//       - DockMemory::bias                                          what nobody ordered
// limited by clamp_acceleration() with the heading v - V.
Vec3 approach_law(const World& world, const DockView& dock, const DockMemory& memory,
                  const AgentView& agent, const ApproachHead& head, double speed);

// s until another contact (not the owner) comes nearer than required_gap to the agent, if it goes
// in at `speed` now and stays latch_time in the socket; infinity: none does. The body origin is
// put on the axis at the shoe's present depth, moves in on the braking curve of approach_law, and
// turns with the owner; contacts keep their velocity and grow as contact_path does. Steps of 0.25
// s, at most 400. A forecast, not a proof: a body that turns towards the corridor later is met by
// the way out.
double corridor_forecast(const World& world, const DockView& dock, double speed);

// May the corridor be entered? For v = Socket::approach_speed, then v / 2, then v / 4: at every
// depth xi of 0, 0.1, 0.25, 0.5, 1, 2, 4, 8 m up to the staging depth, an agent on the axis
// closing at the speed of the curve, that commits approach_law for (1 + latency) periods, must
// have a certified retreat (tilt = capture.angle, no bias). The first v that passes is written to
// dock.approach_speed and memory.approach_speed. False: SpinTooFast.
bool entry_test(const World& world, DockView& dock, DockMemory& memory);

// Decides for an agent with a dock, at its turn in decision order, in place of select().
// False: it is an ordinary agent this tick; the caller calls select(), and nothing but stage,
// front_since, approach_speed and DockView's reason and flags has been changed. True: `decision`
// is filled, world.contingency, intent, their bounds and `decided` are written, the agent's
// rest_velocity is V, and the coast, retreat and retreat_time in the DockMemory belong to the
// plan.
//
//   OUTSIDE (Transit, Staged). False unless DockMemory::front and DockView::wanted. Then in this
//   order, the first that fails is the reason, and false:
//     on station        it has a plan, no give_way, within entry_position and entry_speed of its
//                       target. Else stage Transit. The first time: stage Staged, front_since =
//                       tick.
//     Aligning          angle_error <= entry_angle, rate_error <= entry_rate; sets dock.aligned
//     CorridorTaken     somebody who decided earlier this tick is Inside or Leaving in it
//     SpinTooFast       entry_test
//     CorridorSwept     corridor_forecast < infinity
//     CorridorTaken     candidate `approach` below is not tier 0
//   Then stage Inside, front false.
//   INSIDE. Candidates, each with its plan_retreat() as contingency, evaluated by evaluate()
//   against every body but the owner (collect_bodies with cull = false; rest velocity V) and
//   compared by better(). The first that is tier 0 ends the search.
//     index               acceleration                              base cost
//     preferred           approach_law(approach_speed)                  0
//     nudge               approach_law(approach_speed / 4)              1
//     coast               approach_law(0): stay                         2
//     brake               leave: the retreat of plan_retreat with commit_time and coast_time 0   3
//     keep                approach_remainder: what is left of the last plan  4
//   LEAVING. The same with approach_law(-withdraw_speed) as the only one before brake and keep.
//   A plan that is not certified is tier 4 (invariant_lost), limiter the owner, with
//   violation_gap its margin. With corridor_forecast < infinity (stage Inside) the first three
//   are at best tier 2: it leaves if it can.
//   The intent of every candidate is approach_intent().
bool select_dock(const World& world, std::uint32_t dock, AgentMemory& memory,
                 std::span<ActiveBody> scratch, Decision& decision);

// What is left of an Approach plan at this tick, from the realised state; for candidate `keep`
// and, before anybody has decided, for World::contingency. check_retreat() with commit_time 0, the
// in-flight accelerations of approach_head, the coast for
//   left = (plan_brake_tick - tick) dt - lead + response_delay
// and DockMemory::retreat_time; if left < 0 the retreat is shorter by that much. Rest velocity
// and brake are those in AgentMemory.
Retreat approach_remainder(const World& world, const DockView& dock, const DockMemory& memory,
                           const AgentMemory& plan);

// What the others are told it means to do: to come to rest beside the owner. From position and
// velocity straight to V at the planning acceleration.
Path approach_intent(const World& world, const DockView& dock);

// Turns the order make_order() built into an Approach order, for an agent Inside or Leaving:
// kind, position, velocity (approach_head), acceleration and commit_time (0 for `keep`), the
// coast, the retreat, target_* and tolerances (the socket at second 0), control_point, phase
// (Withdraw when Leaving, ReadyToLatch when DockMemory::ready, else FinalApproach), socket.
// speed_cap is raised to the largest speed relative to V anywhere on the path, acceleration_cap
// to its largest acceleration.
void approach_order(const World& world, const DockView& dock, const DockMemory& memory,
                    const Decision& decision, Guidance& order);

// For an agent that is still locked, with command Withdraw: may the host let go? Asked after
// everybody has decided. The agent as if it were guided and in the socket, with the limits
// planning_limits() gives an agent without a past: its plan_retreat() (commit w x (w x r) for 1 +
// latency periods, tilt = capture.angle) must be certified and keep required_gap + release_margin
// from the published contingency of every other body. Changes nothing.
bool release_clear(const World& world, std::uint32_t agent, std::span<ActiveBody> scratch);

}  // namespace flightweave::detail
