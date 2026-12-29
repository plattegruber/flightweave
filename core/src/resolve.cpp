// Module "resolve": the snapshot as the working model of one tick. See resolve.h.
//
// Everything here is a pure function of the snapshot (plus, for the virtual slot, of the
// agent's own memory). No position is ever invented: where the snapshot gives no usable
// target the result carries a status and zeros that nobody may steer to.
#include "resolve.h"

#include "hashing.h"

namespace flightweave::detail {

namespace {

// Binary search over an id-sorted array of views; npos if absent. Kept local so that this
// module does not depend on anything but the order the caller already established.
template <typename View>
std::uint32_t find_by_id(std::span<const View> views, Id id) {
    std::size_t low = 0;
    std::size_t high = views.size();
    while (low < high) {
        const std::size_t middle = low + (high - low) / 2;
        if (views[middle].in->id < id) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    if (low < views.size() && views[low].in->id == id) {
        return static_cast<std::uint32_t>(low);
    }
    return npos;
}

// The offset of a member without a slot, in frame axes, captured when its leg begins.
Vec3 capture_virtual_slot(const AgentView& agent, const GroupView& group, std::uint64_t seed) {
    const Group& in = *group.in;
    const Quat to_frame = conjugate(group.orientation);
    if (in.mode == GroupMode::Escort) {
        // A station on the shell: the agent's own bearing from the frame origin, at the
        // standoff distance. Only a difference of positions is used.
        if (!(in.standoff > 0)) {
            return {};
        }
        Vec3 bearing = normalized(rotate(to_frame, agent.point - group.position));
        if (bearing == Vec3{}) {
            // Sitting exactly on the origin: no bearing of its own, so a seeded one. It is a
            // direction in frame axes, a pure function of (seed, id).
            bearing = hashed_unit_vector(seed, agent.in->id, no_id, channel::bearing);
        }
        if (bearing == Vec3{}) {
            bearing = Vec3{1, 0, 0};  // unreachable with a working hash; never a zero station
        }
        return bearing * in.standoff;
    }
    // School, Formation: the place the agent has in the group right now. The group then
    // arrives around the frame origin in the shape it has around its centroid. A group of
    // one has offset zero and flies to the origin itself.
    if (group.members == 0) {
        return {};
    }
    return rotate(to_frame, agent.point - group.centroid);
}

// The sphere range a body is checked with: its proxy's, unless it spins. The spheres are
// placed with the attitude of the snapshot and taken to keep it over a prediction; a body
// that turns is its bounding sphere, which holds for any attitude.
void set_compound(const Proxy& proxy, Vec3 angular_velocity, const Snapshot& world,
                  std::uint32_t& first, std::uint32_t& count) {
    first = 0;
    count = 0;
    const std::uint64_t end = std::uint64_t{proxy.first_sphere} + std::uint64_t{proxy.sphere_count};
    if (proxy.sphere_count == 0 || end > world.proxy_spheres.size() ||
        !(angular_velocity == Vec3{})) {
        return;
    }
    first = proxy.first_sphere;
    count = proxy.sphere_count;
}

}  // namespace

void resolve_contacts(const Snapshot& world, std::span<const std::uint32_t> order,
                      std::span<ContactView> out) {
    const std::size_t count = order.size() < out.size() ? order.size() : out.size();
    for (std::size_t k = 0; k < count; ++k) {
        const Contact& in = world.contacts[order[k]];
        ContactView view{};
        view.in = &in;
        // Advanced to the decision instant at constant velocity.
        view.position = in.position + in.velocity * in.age;
        view.velocity = in.velocity;
        view.radius = in.proxy.radius;
        set_compound(in.proxy, in.angular_velocity, world, view.first_sphere, view.sphere_count);
        view.margin = in.margin;
        view.obstacle = in.kind == ContactKind::Obstacle;
        if (!view.obstacle) {
            // The keep-out of traffic widens from the moment the track was taken, so the
            // part accrued over its age is already owed at t = 0.
            view.growth = in.velocity_uncertainty;
            view.growth2 = in.acceleration_bound;
            view.age_growth = view.growth * in.age + view.growth2 * in.age * in.age / 2.0;
        }
        out[k] = view;
    }
}

void resolve_agents(const Snapshot& world, std::span<const std::uint32_t> order,
                    std::span<AgentView> out) {
    const std::size_t count = order.size() < out.size() ? order.size() : out.size();
    for (std::size_t k = 0; k < count; ++k) {
        const Agent& in = world.agents[order[k]];
        AgentView view{};
        view.in = &in;
        view.group = npos;
        view.body = in.state != FlightState::Excluded;
        view.guided = in.state == FlightState::Active && in.ability.authority > 0 &&
                      in.feedback.status != PilotStatus::NoControl;
        view.position = in.position;
        view.velocity = in.velocity;
        // The guided point is fixed to the body: p + R c, moving at v + w x R c.
        view.arm = rotate(in.orientation, in.control_point);
        view.point = view.position + view.arm;
        view.point_velocity = view.velocity + cross(in.angular_velocity, view.arm);
        view.radius = in.proxy.radius;
        set_compound(in.proxy, in.angular_velocity, world, view.first_sphere, view.sphere_count);
        // 0 means "the group's": link_groups fills it in once the group is known.
        view.spacing = in.spacing;
        out[k] = view;
    }
}

void resolve_groups(const Snapshot& world, const Config& config,
                    std::span<const std::uint32_t> order, std::span<const AgentView> agents,
                    std::span<const ContactView> contacts, std::span<GroupView> out) {
    const std::size_t count = order.size() < out.size() ? order.size() : out.size();
    for (std::size_t k = 0; k < count; ++k) {
        const Group& in = world.groups[order[k]];
        const Frame& frame = in.frame;
        GroupView view{};
        view.in = &in;
        view.target_status = Status::MissingTarget;

        if (frame.anchor_kind == Entity::Agent) {
            // The frame is a body of this snapshot, already at the decision instant. Its
            // acceleration is not known and is taken as zero.
            const std::uint32_t index = find_by_id(agents, frame.anchor);
            if (index != npos) {
                const AgentView& anchor = agents[index];
                view.target_status = Status::Valid;
                view.position = anchor.position;
                view.velocity = anchor.velocity;
                view.orientation = anchor.in->orientation;
                view.angular_velocity = anchor.in->angular_velocity;
            }
        } else if (frame.anchor_kind == Entity::Contact) {
            const std::uint32_t index = find_by_id(contacts, frame.anchor);
            if (index != npos) {
                const ContactView& anchor = contacts[index];
                view.target_status = Status::Valid;
                view.position = anchor.position;  // advanced by the contact's own age
                view.velocity = anchor.velocity;
                view.orientation = anchor.in->orientation;
                view.angular_velocity = anchor.in->angular_velocity;
            }
        } else if (frame.anchor_kind == Entity::None && frame.valid) {
            // A track given by the host, advanced by its age at constant acceleration. A
            // stale one is still advanced (it is the best description of the frame there
            // is, for reports) but its status keeps every member from flying to it.
            const double age = frame.age;
            view.target_status = age > config.routing.max_target_age ? Status::StaleTarget
                                                                     : Status::Valid;
            view.position =
                    frame.position + frame.velocity * age + frame.acceleration * (age * age / 2.0);
            view.velocity = frame.velocity + frame.acceleration * age;
            view.acceleration = frame.acceleration;
            view.orientation = frame.orientation;
            view.angular_velocity = frame.angular_velocity;
        }
        // Anything else (anchor absent, no track, an anchor kind that cannot be one) stays
        // MissingTarget with a zero pose that resolve_target never turns into a position.
        out[k] = view;
    }
}

void link_groups(std::span<AgentView> agents, std::span<GroupView> groups) {
    const std::span<const GroupView> lookup{groups.data(), groups.size()};
    for (AgentView& agent : agents) {
        agent.group = agent.in->group == no_id ? npos : find_by_id(lookup, agent.in->group);
        if (agent.group != npos && !(agent.spacing > 0)) {
            agent.spacing = groups[agent.group].in->style.spacing;
        }
    }
    // Statistics per group over its body members, in ascending id. Positions are summed as
    // offsets from the first member, so only differences of input positions are used and a
    // shifted origin changes the result by rounding of the shift alone.
    for (std::uint32_t g = 0; g < groups.size(); ++g) {
        GroupView& group = groups[g];
        std::uint32_t members = 0;
        Vec3 first{};
        Vec3 offset_sum{};
        Vec3 velocity_sum{};
        for (const AgentView& agent : agents) {
            if (agent.group != g || !agent.body) {
                continue;
            }
            if (members == 0) {
                first = agent.position;
            } else {
                offset_sum = offset_sum + (agent.position - first);
            }
            velocity_sum = velocity_sum + agent.velocity;
            ++members;
        }
        group.members = members;
        if (members > 0) {
            const double n = static_cast<double>(members);
            group.centroid = first + offset_sum * (1.0 / n);
            group.mean_velocity = velocity_sum * (1.0 / n);
        } else {
            group.centroid = {};
            group.mean_velocity = {};
        }
    }
}

Target resolve_target(const AgentView& agent, const GroupView* group, AgentMemory& memory,
                      std::uint64_t seed) {
    const Agent& in = *agent.in;
    Target target{};

    if (in.group == no_id) {
        // Ungrouped: a fixed point of the reference frame, or nothing to fly to.
        target.status = Status::Valid;
        if (in.has_destination) {
            target.has_goal = true;
            target.position = in.destination;
        }
        return target;
    }

    if (group == nullptr) {
        // The agent names a group the snapshot does not hold.
        target.status = Status::MissingTarget;
        return target;
    }

    target.anchor_kind = group->in->frame.anchor_kind;
    target.anchor = group->in->frame.anchor;
    if (target.anchor_kind != Entity::Agent && target.anchor_kind != Entity::Contact) {
        target.anchor_kind = Entity::None;
        target.anchor = no_id;
    }

    if (group->target_status != Status::Valid) {
        // Stale or missing: no position, no rest velocity. The caller keeps the remembered
        // rest velocity and the agent coasts under protection.
        target.status = group->target_status == Status::StaleTarget ? Status::StaleTarget
                                                                    : Status::MissingTarget;
        return target;
    }

    Vec3 offset{};
    if (in.has_slot) {
        offset = in.slot;
    } else if (memory.has_virtual_slot) {
        offset = memory.virtual_slot;
    } else {
        offset = capture_virtual_slot(agent, *group, seed);
        if (agent.guided) {
            // Latched for the leg (begin_leg clears it). A body that is not being flown
            // keeps none: it takes its place when it is first guided.
            memory.has_virtual_slot = true;
            memory.virtual_slot = offset;
        }
    }

    // A point fixed in a frame with origin P, velocity V, acceleration A, attitude R and
    // angular velocity w (taken as constant), at r = R * offset:
    //   position      P + r
    //   velocity      V + w x r
    //   acceleration  A + w x (w x r)        (centripetal; dw/dt is not known)
    const Vec3 r = rotate(group->orientation, offset);
    const Vec3 w = group->angular_velocity;
    const Vec3 spin = cross(w, r);
    target.status = Status::Valid;
    target.has_goal = true;
    target.offset = offset;
    target.position = group->position + r;
    target.velocity = group->velocity + spin;
    target.acceleration = group->acceleration + cross(w, spin);
    target.rest_velocity = group->velocity;
    return target;
}

}  // namespace flightweave::detail
