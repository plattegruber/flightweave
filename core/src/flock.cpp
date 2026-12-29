// Module "flock": cohesion, alignment and separation over same-group neighbours.
#include "flock.h"

#include <cmath>

#include "hashing.h"

namespace flightweave::detail {

namespace {

Vec3 clamp_length(Vec3 v, double limit) {
    const double size2 = length_squared(v);
    if (!(size2 > limit * limit)) {
        return v;
    }
    return v * (limit / std::sqrt(size2));
}

// Where a member belongs relative to the frame origin, reference axes. A member whose slot is
// not known (not guided and without a slot of its own) counts as being on station.
Vec3 station_offset(const AgentView& member, const GroupView& group) {
    if (member.target.status == Status::Valid && member.target.has_goal) {
        return member.target.position - group.position;
    }
    if (member.in != nullptr && member.in->has_slot) {
        return rotate(group.orientation, member.in->slot);
    }
    return member.position - group.position;
}

}  // namespace

FlockTerms flock_terms(const World& world, std::uint32_t agent, const Style& style,
                       const Traits& traits, double cruise, double fade) {
    FlockTerms out;
    const AgentView& self = world.agents[agent];
    const double weight = (1.0 - style.rigidity) * fade;
    if (self.group == npos || !(cruise > 0.0) || !(weight > 0.0)) {
        return out;
    }
    const GroupView& group = world.groups[self.group];
    const GroupMode mode = group.in != nullptr ? group.in->mode : GroupMode::School;

    // Cohesion pulls toward the neighbours' centroid. Taken on raw positions it would drag a
    // member off its station, so in a formation the positions are first reduced by the slot
    // offsets (p - slot), and in a school the same reduction is blended in as the berth fade
    // falls: share 0 in transit, 1 at the berth, with no step in between. Separation always
    // uses the real distances: it is about the bodies, not about the stations.
    double share = 0.0;
    if (mode == GroupMode::Formation) {
        share = 1.0;
    } else if (mode == GroupMode::School) {
        share = fade < 1.0 ? 1.0 - (fade > 0.0 ? fade : 0.0) : 0.0;
    }
    const Vec3 own_station = share > 0.0 ? station_offset(self, group) : Vec3{};

    const double spacing =
            (self.spacing > 0.0 ? self.spacing : style.spacing) * traits.spacing_factor;
    const double range2 = style.neighbor_range * style.neighbor_range;
    const Id own_id = self.in != nullptr ? self.in->id : no_id;

    std::uint32_t neighbours = 0;
    Vec3 offset_sum{};    // of (neighbour - self), slot-reduced
    Vec3 velocity_sum{};  // of (neighbour velocity - own velocity)
    Vec3 push{};
    for (std::uint32_t j = 0; j < world.agents.size(); ++j) {  // ascending id
        const AgentView& other = world.agents[j];
        if (j == agent || !other.body || other.group != self.group) {
            continue;
        }
        const Vec3 delta = other.position - self.position;
        const double distance2 = length_squared(delta);
        if (distance2 > range2) {
            continue;
        }
        ++neighbours;
        Vec3 reduced = delta;
        if (share > 0.0) {
            reduced = reduced - (station_offset(other, group) - own_station) * share;
        }
        offset_sum = offset_sum + reduced;
        velocity_sum = velocity_sum + (other.velocity - self.velocity);
        if (spacing > 0.0 && distance2 < spacing * spacing) {
            const double distance = std::sqrt(distance2);
            if (distance > 0.0) {
                push = push - delta * ((1.0 - distance / spacing) / distance);
            } else {
                // Coincident centres have no direction; both parties take mirror images of one
                // hashed vector so that they part instead of pushing the same way.
                const Id other_id = other.in != nullptr ? other.in->id : no_id;
                const bool lower = own_id < other_id;
                const Vec3 apart = hashed_unit_vector(world.seed, lower ? own_id : other_id,
                                                      lower ? other_id : own_id,
                                                      channel::separation);
                push = push + (lower ? apart : -apart);
            }
        }
    }
    if (neighbours == 0) {
        return out;
    }
    const double limit = 0.25 * cruise;
    const double inverse = 1.0 / static_cast<double>(neighbours);
    if (spacing > 0.0) {
        out.cohesion = clamp_length(offset_sum * (inverse / spacing), 1.0) *
                       (weight * style.cohesion * limit);
    }
    out.alignment = clamp_length(velocity_sum * (inverse * weight * style.alignment), limit);
    out.separation = clamp_length(push * (weight * style.separation * limit), limit);
    out.total = clamp_length(out.cohesion + out.alignment + out.separation, limit);
    return out;
}

}  // namespace flightweave::detail
