// Module "progress": the stall ladder and the arrival latch. Specified in progress.h.
#include "progress.h"

#include <array>

#include "arrival.h"
#include "route.h"
#include "sides.h"

namespace flightweave::detail {

namespace {

// How long an agent backs out of a stand-off, in units of Progress::flip_cooldown.
constexpr double stand_off_cooldowns = 2.0;
// How far: until the two centres are this many times both radii apart.
constexpr double stand_off_reach = 3.0;
// How long after Progress::blocked_after an agent stops trying, in the same units: the last
// thing tried, the senior's stand-off, begins at blocked_after and lasts two, and there is one
// more to use the room it made.
constexpr double last_try_cooldowns = stand_off_cooldowns + 1.0;

// Index of the agent with this id, npos if it is not in the snapshot. Agents are in
// ascending id.
std::uint32_t find_agent_view(const World& world, Id id) {
    std::uint32_t low = 0;
    std::uint32_t high = static_cast<std::uint32_t>(world.agents.size());
    while (low < high) {
        const std::uint32_t middle = low + (high - low) / 2;
        if (world.agents[middle].in->id < id) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    return low < world.agents.size() && world.agents[low].in->id == id ? low : npos;
}

// Seconds between two ticks, zero if `since` is not in the past.
double seconds_since(Tick tick, Tick since, double dt) {
    return tick > since ? static_cast<double>(tick - since) * dt : 0.0;
}

// The stall ladder applies to an agent that is flown toward a target it has not reached.
// Not one that has given up its station for a body that is going by (giveway.h): it waits on
// purpose, says so, and starts a fresh record when it turns back.
bool can_stall(const AgentView& agent, const AgentMemory& memory) {
    return agent.guided && agent.target.status == Status::Valid && agent.target.has_goal &&
           !memory.holding && !agent.give_way.active;
}

// True if this agent flipped a side since it last made progress. A flip and a progress reset
// never share a tick (update_stall returns before the ladder on a reset), so `>=` only matters
// for Progress::flip_after == 0, where the flip may fall on the tick after the reset.
bool flipped_this_stall(const AgentMemory& memory) {
    return memory.has_flipped && memory.flip_tick >= memory.progress_tick;
}

// Reverses whatever decides the way round the limiter. Returns false if there is nothing to
// reverse.
//
// A routed detour and a latched passing side describe the same choice in two places: the
// detour normal turns the preference (detour.h), the side ranks the candidates (select.h).
// When the limiter is the detour obstacle both are reversed together, or the preference and
// the ranking would pull opposite ways for the rest of the pass.
bool flip_against_limiter(AgentMemory& memory) {
    if (memory.limiter_kind == Entity::None || memory.limiter_id == no_id) {
        return false;
    }
    bool flipped = flip_side(memory, memory.limiter_kind, memory.limiter_id);
    if (memory.limiter_kind == Entity::Contact && memory.detour_obstacle != no_id &&
        memory.limiter_id == memory.detour_obstacle) {
        memory.detour_normal = -memory.detour_normal;
        flipped = true;
    }
    return flipped;
}

// Whether the agent is as good as at its berth: its body covers it.
bool at_berth(const AgentView& agent) {
    return length_squared(agent.point - agent.target.position) < agent.radius * agent.radius;
}

// `v` without its part along unit vector `e`, normalised; zero if nothing is left.
Vec3 perpendicular_part(Vec3 v, Vec3 e) {
    const Vec3 rest = v - dot(v, e) * e;
    // A side is a unit vector, so 1e-6 here is an angle of about a microradian from the aim.
    return length_squared(rest) > 1e-12 ? normalized(rest) : Vec3{};
}

// The side implied by a routed detour: the agent turns toward n = unit(m x c) (m the latched
// plane normal, c the vector to the obstacle's centre; detour.h), so at closest approach it is
// displaced from the obstacle along +n.
Vec3 detour_side(const World& world, const AgentView& agent, const AgentMemory& memory) {
    if (memory.limiter_kind != Entity::Contact || memory.detour_obstacle == no_id ||
        memory.limiter_id != memory.detour_obstacle) {
        return {};
    }
    for (const ContactView& contact : world.contacts) {  // ascending id; ids are unique
        if (contact.in != nullptr && contact.in->id == memory.detour_obstacle) {
            return normalized(cross(memory.detour_normal, contact.position - agent.point));
        }
    }
    return {};
}

// What is left to fly: not the distance to the target but the way there from where the agent
// can first be at rest relative to it. With r the vector to the target, w the agent's
// velocity relative to the target's and b the arrival brake, braking straight takes it
// s = |w|^2 / 2b along w, so
//     path to go = s + |r - s * unit(w)|.
// Never less than the distance (triangle inequality), and equal to it exactly when the agent
// flies straight at its target and can still stop there, which is a normal approach. It is
// d + 2s for an agent flying straight away, 2s - d for one that will overshoot, and for one
// that comes past its target at speed it does not dip as the distance does. It falls while
// an agent that is carried away from its target brakes (at more than b / 2), which the bare
// distance does not: an agent sent back the way it came, one that was passed by its target,
// or one whose frame changed its velocity gets further away for seconds while doing exactly
// what it should, and must not be called stalled for it.
double path_to_go(const AgentView& agent, Vec3 to_target) {
    const double brake = agent.planning.arrival_brake;
    if (!(brake > 0)) {
        return length(to_target);
    }
    const Vec3 relative = agent.point_velocity - agent.target.velocity;
    const double speed = length(relative);
    const double stopping = speed * speed / (2 * brake);
    // s * unit(w) = w * (|w| / 2b): no division by the speed.
    return stopping + length(to_target - relative * (speed / (2 * brake)));
}

// What is left to fly to a waypoint. A waypoint is flown THROUGH, not stopped at, so the
// stopping distance of path_to_go has no place here: for an agent coming up to its waypoint
// at cruise that measure stops falling one stopping distance out (from there it reads
// 2s - d, "must overshoot"), and the agent was Waiting for the last seconds of every run.
// Only the speed that carries the agent AWAY from the waypoint has to be undone first: with
// u that speed (zero when it is closing) the way to go is
//     d + u^2 / b,
// the distance from where that part of its velocity is gone, plus the way out there. Like
// path_to_go it falls while an agent that is carried away brakes at more than b / 2, so the
// turn after a waypoint is not a stall either.
double run_to_go(const AgentView& agent, Vec3 to_aim, Vec3 aim_velocity) {
    const double distance = length(to_aim);
    const double brake = agent.planning.arrival_brake;
    if (!(distance > 0) || !(brake > 0)) {
        return distance;
    }
    const double away = -dot(agent.point_velocity - aim_velocity, to_aim) / distance;
    return away > 0 ? distance + away * away / brake : distance;
}

// The largest acceleration of the agent and its target relative to one another, m/s^2: the
// agent's own limits plus the target's feedforward.
double largest_acceleration(const AgentView& agent) {
    double a = agent.planning.acceleration;
    if (agent.planning.contingency_brake > a) {
        a = agent.planning.contingency_brake;
    }
    if (agent.planning.arrival_brake > a) {
        a = agent.planning.arrival_brake;
    }
    return a + length(agent.target.acceleration);
}

// The most that what is left to fly can grow in one tick of `dt` through the motion of the
// agent and of its target, as opposed to the target being put somewhere else. With w the
// relative velocity, a the largest relative acceleration (the agent's own limits plus the
// target's feedforward) and b the arrival brake, over one tick |dr| <= |w| dt + a dt^2 / 2
// and |dw| <= a dt, and
//   path_to_go = s + |r - s unit(w)|, s = |w|^2 / 2b:
//       ds <= (|w| |dw| + |dw|^2 / 2) / b,  s |d unit(w)| <= |w| |dw| / 2b
//       growth <= |dr| + 2 ds + s |d unit(w)| <= |dr| + (2.5 |w| |dw| + |dw|^2) / b
//   run_to_go = d + u^2 / b, u = the part of w away from the aim (at distance d):
//       du <= |dw| + |w| |dr| / d
//       growth <= |dr| + (2 |w| du + du^2) / b
// taken with 3 for 2.5 and one progress_epsilon on top. Within a few |dr| of a waypoint the
// second bound is as large as the measure itself and nothing is concluded there.
double largest_growth(const AgentView& agent, Vec3 relative_velocity, double distance,
                      bool on_route, double epsilon, double dt) {
    const double brake = agent.planning.arrival_brake;
    if (!(brake > 0)) {
        return infinity;
    }
    const double a = largest_acceleration(agent);
    const double speed = length(relative_velocity);
    const double dw = a * dt;
    const double dr = speed * dt + 0.5 * dw * dt;
    if (!on_route) {
        return epsilon + dr + (3.0 * speed * dw + dw * dw) / brake;
    }
    if (!(distance > 4.0 * dr)) {
        return infinity;
    }
    const double du = dw + speed * dr / distance;
    return epsilon + dr + (3.0 * speed * du + du * du) / brake;
}

}  // namespace

void notice_moved_target(const AgentView& agent, AgentMemory& memory, const Config& config,
                         std::uint32_t elapsed_ticks, double dt) {
    if (!can_stall(agent, memory)) {
        memory.last_to_target = AgentMemory{}.last_to_target;
        return;
    }
    const std::array<float, 3> last = memory.last_to_target;
    const Vec3 now = agent.target.position - agent.point;
    memory.last_to_target = {static_cast<float>(now.x), static_cast<float>(now.y),
                             static_cast<float>(now.z)};
    if (!(static_cast<double>(last[0]) < infinity)) {
        return;  // not measured at the last tick
    }
    const Vec3 before{static_cast<double>(last[0]), static_cast<double>(last[1]),
                      static_cast<double>(last[2])};
    const double t = static_cast<double>(elapsed_ticks) * dt;
    const double a = largest_acceleration(agent);
    const Vec3 flown = now - (agent.target.velocity - agent.point_velocity) * t;
    // Single precision holds `before` to about one part in 10^7.
    const double bound = config.progress.progress_epsilon + a * t * t + 1e-6 * length(before);
    if (length_squared(flown - before) > bound * bound) {
        memory.best_remaining = infinity;
        memory.stand_off_id = no_id;
        memory.stand_off_tick = 0;
    }
}

std::uint8_t update_stall(const AgentView& agent, AgentMemory& memory, const Config& config,
                          Tick tick, double dt, const RouteAim* aim) {
    const Progress& progress = config.progress;

    if (!can_stall(agent, memory)) {
        // Holding, no goal, no valid target, or not flown at all: nothing to measure against.
        // The record is dropped as well, so that an agent that later leaves its station or
        // gets its target back starts from where it then is, not from a distance it can no
        // longer improve on.
        memory.best_remaining = infinity;
        memory.last_remaining = AgentMemory{}.last_remaining;
        memory.progress_tick = tick;
        memory.stall_stage = 0;
        return 0;
    }

    // What it is flown at: the waypoint of the run in progress while the route has one
    // ahead, else the target. Measured to the final target, any run of a route that does not
    // lead toward it was a stall however well it was flown.
    const bool on_route = aim != nullptr && !aim->final_leg;
    const Vec3 to_target = (on_route ? aim->position : agent.target.position) - agent.point;
    const double distance = length(to_target);

    // On the way round taken berths (berth.h) the way is longer than the straight line by
    // what the preference found at the last tick. A climb out of a block of berths does not
    // bring the agent nearer to its own, and without this was a stall.
    const double remaining = on_route ? run_to_go(agent, to_target, aim->velocity)
                                      : path_to_go(agent, to_target) +
                                                static_cast<double>(memory.berth_extra);

    // A target that was moved, once more (notice_moved_target sees one that was put somewhere
    // else): a frame given another velocity, or a way round taken berths that appeared or
    // ended. What is left to fly can only grow so fast by flying (largest_growth); when it
    // has grown by more than that since the last tick, the target or the way to it is not
    // what it was, and the record set against the old one says nothing about the new one.
    // Without this an agent sent on from a destination it had reached was "without progress"
    // for the whole flight to the next: Waiting after 2 s, Blocked with host_assist after
    // 15 s, in open space at cruise. The record starts afresh, exactly as on a new leg; the route
    // position and the leg length stay (the route was not changed).
    {
        const double before = static_cast<double>(memory.last_remaining);
        memory.last_remaining = static_cast<float>(remaining);
        const Vec3 relative =
                agent.point_velocity - (on_route ? aim->velocity : agent.target.velocity);
        // Single precision holds `before` to about one part in 10^7.
        const double grown = remaining - before - 1e-6 * remaining;
        if (grown > largest_growth(agent, relative, distance, on_route,
                                   progress.progress_epsilon, dt)) {
            memory.best_remaining = infinity;
        }
    }

    // Within one epsilon of the target there is no further progress this measure could see:
    // the agent is there, as far as the ladder can tell. Without this an agent settling on
    // its slot along the arrival curve (d / T near the slot: the last half metre takes
    // seconds), or one tracking a slot it is not yet allowed to hold, would report Waiting
    // and in the end Blocked while doing exactly what it should.
    // What it records is still what is left to fly, not the bare distance: an agent that
    // comes through its target too fast to stop there has not been as close as it looks, and
    // a record of a few centimetres would be one it cannot improve on while it turns round.
    if (distance <= progress.progress_epsilon) {
        if (remaining < memory.best_remaining) {
            memory.best_remaining = remaining;
        }
        memory.progress_tick = tick;
        memory.stall_stage = 0;
        return 0;
    }

    // Progress: epsilon less left to fly than ever before on this leg. A fresh leg has
    // best_remaining infinite, so its first tick always counts.
    if (remaining <= memory.best_remaining - progress.progress_epsilon) {
        memory.best_remaining = remaining;
        memory.progress_tick = tick;
        memory.stall_stage = 0;
        return 0;
    }

    const double stalled = seconds_since(tick, memory.progress_tick, dt);
    std::uint8_t stage = 0;
    if (stalled >= progress.waiting_after) {
        stage = 1;
    }
    if (stalled >= progress.sidestep_after) {
        stage = 2;
    }
    if (stalled >= progress.flip_after) {
        stage = 3;
        // One flip per stall, and none within the cooldown of the last one whichever stall
        // that was in. If there is nothing to flip yet (no limiter, no latched side), or the
        // cooldown still runs, it is tried again on the following ticks.
        if (!flipped_this_stall(memory)) {
            const bool cooled = !memory.has_flipped ||
                                seconds_since(tick, memory.flip_tick, dt) >= progress.flip_cooldown;
            if (cooled && flip_against_limiter(memory)) {
                memory.has_flipped = true;
                memory.flip_tick = tick;
            }
        }
    }
    if (stalled >= progress.blocked_after) {
        stage = 4;
    }
    memory.stall_stage = stage;
    return stage;
}

bool has_given_up(const World& world, const AgentMemory& memory) {
    const Progress& progress = world.config->progress;
    return memory.stall_stage >= 4 &&
           seconds_since(world.tick, memory.progress_tick, world.dt) >=
                   progress.blocked_after + last_try_cooldowns * progress.flip_cooldown;
}

bool backing_out(const World& world, const AgentMemory& memory) {
    return memory.stand_off_id != no_id &&
           seconds_since(world.tick, memory.stand_off_tick, world.dt) <
                   stand_off_cooldowns * world.config->progress.flip_cooldown;
}

void update_stand_off(const World& world, std::uint32_t agent, AgentMemory& memory) {
    const AgentView& self = world.agents[agent];
    if (!can_stall(self, memory)) {
        memory.stand_off_id = no_id;
        memory.stand_off_tick = 0;
        return;
    }
    if (memory.stall_stage < 3 || memory.limiter_kind != Entity::Agent ||
        (memory.stand_off_id != no_id && (memory.stand_off_id == memory.limiter_id ||
                                          memory.stand_off_tick >= memory.progress_tick))) {
        return;
    }
    const std::uint32_t other = find_agent_view(world, memory.limiter_id);
    if (other == npos || other == agent) {
        return;
    }
    const AgentView& them = world.agents[other];
    const AgentMemory& theirs = world.memory[other];
    if (theirs.stall_stage < 3 || !can_stall(them, theirs) ||
        !(them.rest_velocity == self.rest_velocity)) {
        return;
    }
    // One that is as good as at its berth is not what has to move: the other one is, however
    // the two rank. But only if the other one is held up by it in turn and so will move.
    const bool here = at_berth(self);
    const bool there = at_berth(them);
    if (here && !there && theirs.limiter_kind == Entity::Agent &&
        theirs.limiter_id == self.in->id) {
        return;
    }
    const bool outranked = them.in->priority != self.in->priority
                                   ? them.in->priority > self.in->priority
                                   : them.in->id < self.in->id;
    const bool junior = here == there ? outranked : there;
    const Progress& progress = world.config->progress;
    const double after = junior ? 0.5 * (progress.flip_after + progress.blocked_after)
                                : progress.blocked_after;
    if (seconds_since(world.tick, memory.progress_tick, world.dt) < after) {
        return;
    }
    memory.stand_off_id = memory.limiter_id;
    memory.stand_off_tick = world.tick;
}

Vec3 stand_off_away(const World& world, std::uint32_t agent, const AgentMemory& memory) {
    if (!backing_out(world, memory)) {
        return {};
    }
    const std::uint32_t other = find_agent_view(world, memory.stand_off_id);
    if (other == npos) {
        return {};
    }
    return normalized(world.agents[agent].position - world.agents[other].position);
}

double stand_off_room(const World& world, std::uint32_t agent, const AgentMemory& memory) {
    const std::uint32_t other = find_agent_view(world, memory.stand_off_id);
    if (other == npos) {
        return 0;
    }
    const AgentView& self = world.agents[agent];
    const AgentView& them = world.agents[other];
    const double room = stand_off_reach * (self.radius + them.radius) -
                        length(self.position - them.position);
    return room > 0 ? room : 0.0;
}

Vec3 stall_sidestep(const World& world, std::uint32_t agent, const AgentMemory& memory,
                    Vec3 aim_direction, double cruise) {
    if (memory.stall_stage < 2 || memory.limiter_kind == Entity::None ||
        memory.limiter_id == no_id || agent >= world.agents.size() || world.config == nullptr ||
        !(cruise > 0)) {
        return {};
    }
    const AgentView& self = world.agents[agent];

    Vec3 side{};
    if (const PassingSide* latched = find_side(memory, memory.limiter_kind, memory.limiter_id)) {
        side = latched->side;
    } else {
        side = detour_side(world, self, memory);
    }
    if (side == Vec3{}) {
        return {};
    }

    // Sideways only: the step must not add to or take from the speed along the aim, or it
    // would fight the arrival curve. A side that points along the aim itself (the limiter is
    // dead ahead and the side says "be in front") has no sideways part; the agent's own
    // persistent lateral axis then names the direction.
    const Vec3 aim = normalized(aim_direction);
    Vec3 direction = perpendicular_part(side, aim);
    if (direction == Vec3{}) {
        direction = perpendicular_part(memory.lateral_axis, aim);
    }
    return (world.config->progress.sidestep_fraction * cruise) * direction;
}

void update_arrival(const AgentView& agent, const ArrivalPolicy& policy, bool chose_hold,
                    AgentMemory& memory, Tick tick, double dt) {
    // Inside the tolerances of a stand-off (giveway.h) is not inside those of the station.
    const bool inside = agent.target.status == Status::Valid && agent.target.has_goal &&
                        !agent.give_way.active && inside_arrival(agent, policy);
    if (inside && !memory.inside) {
        memory.hold_since = tick;  // a new stay begins
    }
    memory.inside = inside;
    memory.holding = chose_hold;

    if (inside) {
        // hold_since <= tick here: it was set on this tick or on an earlier one.
        if (seconds_since(tick, memory.hold_since, dt) >= policy.hold_time) {
            memory.arrived = true;
        }
    } else if (!chose_hold) {
        // Off its station and not keeping it: no longer arrived. An agent that has arrived
        // and still holds stays arrived while its pilot's position loop wanders a little
        // outside the tolerances (the hold allowance covers that, arrival.h), so a group's
        // `ready` does not flicker.
        memory.arrived = false;
    }
}

}  // namespace flightweave::detail
