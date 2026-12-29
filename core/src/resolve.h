// Internal. Turns the snapshot into the working model: bodies advanced to the decision
// instant, frames and anchors looked up, each agent's target point found.
//
// A missing anchor, an unknown group, an invalid or stale track never becomes a position.
// They become Status::MissingTarget or StaleTarget and the agent coasts under protection.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// One ContactView per contact, in `order` (ascending id). Position is advanced by
// Contact::age at constant velocity. For Traffic, growth = velocity_uncertainty, growth2 =
// acceleration_bound and age_growth = growth * age + growth2 * age^2 / 2; all zero for an
// Obstacle.
void resolve_contacts(const Snapshot& world, std::span<const std::uint32_t> order,
                      std::span<ContactView> out);

// One AgentView per agent, in `order`: kinematics of the body origin and of the guided point
// (arm = R * control_point, point = position + arm, point_velocity = velocity + w x arm),
// radius, spacing, and the flags
//   body   = state != Excluded
//   guided = state == Active && ability.authority > 0 && feedback.status != NoControl.
// `group`, `planning`, `target` and `rest_velocity` are left for the functions below.
// `spacing` is Agent::spacing as given; link_groups replaces a zero with the group's.
void resolve_agents(const Snapshot& world, std::span<const std::uint32_t> order,
                    std::span<AgentView> out);

// One GroupView per group, in `order`. The frame is the anchor's state when
// Frame::anchor_kind is Agent or Contact (looked up by id in `agents` / `contacts`; an
// Excluded agent is a valid anchor), else the given track advanced by Frame::age:
//   position += velocity * age + acceleration * age^2 / 2,  velocity += acceleration * age.
// target_status is MissingTarget if the anchor is absent or Frame::valid is false,
// StaleTarget if a given track is older than Config::routing.max_target_age, else Valid.
// Orientation is not advanced; angular velocity is taken as it is.
void resolve_groups(const Snapshot& world, const Config& config,
                    std::span<const std::uint32_t> order, std::span<const AgentView> agents,
                    std::span<const ContactView> contacts, std::span<GroupView> out);

// Sets AgentView::group for every agent (npos for no_id or an unknown id) and fills each
// group's members, centroid and mean_velocity over its body members, summing in ascending id.
// A grouped agent with Agent::spacing == 0 gets its group's Style::spacing.
void link_groups(std::span<AgentView> agents, std::span<GroupView> groups);

// The target of one guided agent.
//   grouped, group Valid:
//     offset   = Agent::slot if has_slot, else the virtual slot (captured into `memory` the
//                first time on each leg: School and Formation take the agent's offset from the
//                group centroid, Escort takes standoff * unit(offset from the frame origin),
//                both expressed in frame axes; a zero offset uses channel::bearing; the
//                offset is that of the guided point, and it is only latched for a guided
//                agent)
//     position = frame position + R * offset
//     velocity = frame velocity + w x (R * offset)
//     acceleration = frame acceleration + w x (w x (R * offset))
//     rest_velocity = frame velocity
//   grouped, group Stale or Missing, or the group id is unknown:
//     status as the group's (MissingTarget for unknown); no position; rest_velocity is left
//     zero and the caller keeps the remembered one
//   ungrouped with a destination: position = destination, everything else zero, Valid
//   ungrouped without: Valid with has_goal = false
Target resolve_target(const AgentView& agent, const GroupView* group, AgentMemory& memory,
                      std::uint64_t seed);

}  // namespace flightweave::detail
