// Module "progress": the stall ladder and the arrival latch. Specified in progress.h.
#include "progress.h"

#include "arrival.h"
#include "sides.h"

namespace flightweave::detail {

namespace {

// Seconds between two ticks, zero if `since` is not in the past.
double seconds_since(Tick tick, Tick since, double dt) {
    return tick > since ? static_cast<double>(tick - since) * dt : 0.0;
}

// The stall ladder applies to an agent that is flown toward a target it has not reached.
bool can_stall(const AgentView& agent, const AgentMemory& memory) {
    return agent.guided && agent.target.status == Status::Valid && agent.target.has_goal &&
           !memory.holding;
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

}  // namespace

std::uint8_t update_stall(const AgentView& agent, AgentMemory& memory, const Config& config,
                          Tick tick, double dt) {
    const Progress& progress = config.progress;

    if (!can_stall(agent, memory)) {
        // Holding, no goal, no valid target, or not flown at all: nothing to measure against.
        // The record is dropped as well, so that an agent that later leaves its station or
        // gets its target back starts from where it then is, not from a distance it can no
        // longer improve on.
        memory.best_remaining = infinity;
        memory.progress_tick = tick;
        memory.stall_stage = 0;
        return 0;
    }

    const double remaining = length(agent.target.position - agent.point);

    // Progress: epsilon closer than ever before on this leg. A fresh leg has best_remaining
    // infinite, so its first tick always counts.
    if (remaining <= memory.best_remaining - progress.progress_epsilon) {
        memory.best_remaining = remaining;
        memory.progress_tick = tick;
        memory.stall_stage = 0;
        return 0;
    }
    // Within one epsilon of the target there is no further progress this measure could see:
    // the agent is there, as far as the ladder can tell. Without this an agent settling on
    // its slot along the arrival curve (d / T near the slot: the last half metre takes
    // seconds), or one tracking a slot it is not yet allowed to hold, would report Waiting
    // and in the end Blocked while doing exactly what it should.
    if (remaining <= progress.progress_epsilon) {
        if (remaining < memory.best_remaining) {
            memory.best_remaining = remaining;
        }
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
    const bool inside = agent.target.status == Status::Valid && agent.target.has_goal &&
                        inside_arrival(agent, policy);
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
