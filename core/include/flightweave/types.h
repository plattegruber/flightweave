// Identifiers, capacities and collision proxies shared by inputs and outputs.
#pragma once

#include <cstddef>
#include <cstdint>

#include "flightweave/config.h"
#include "flightweave/math.h"

namespace flightweave {

// Persistent identifier chosen by the host. Agents, groups, contacts and sockets each have their
// own id space: agent 7, group 7 and contact 7 may all exist. Within one kind ids must be unique
// in a snapshot. Every tie in the library is broken by id, never by array position.
using Id = std::uint64_t;
inline constexpr Id no_id = ~Id{0};  // "none"; never valid as an entity's own id

// Coordination tick index.
using Tick = std::uint64_t;

// What an id refers to. Used wherever an id of more than one kind can appear.
enum class Entity : std::uint8_t {
    None,
    Agent,
    Group,
    Contact,
    Waypoint,     // id is the index into Snapshot::waypoints
    ProxySphere,  // id is the index into Snapshot::proxy_spheres
    Clock,
    Config,
    Memory,
    Workspace,
    Output,
    Socket,  // release B; ids of their own, like agents, groups and contacts
};

// Collision proxy of one body. `radius` bounds the whole body about its body origin and is
// always required (> 0). With sphere_count == 0 the body is that one sphere. Otherwise the
// body is the union of Snapshot::proxy_spheres[first_sphere, first_sphere + sphere_count):
// `radius` is used first, and the spheres only when it is not enough to show clearance.
// Every sphere of the range must lie inside `radius` (|center| + its radius <= radius), or
// the snapshot is rejected with Problem::ProxyRangeInvalid for the owner. Ranges may be
// shared: many bodies of one shape can name the same spheres.
//
// The spheres are fixed to the body at the orientation the snapshot gives it and are taken
// to keep that attitude over a prediction. A body with a non-zero angular velocity is
// therefore checked as its bounding sphere alone, which holds for any attitude.
// Clearance, the limiting gap of an order and the detour round an obstacle use the spheres;
// passing sides, tangent manoeuvres and the flock terms use the bounding sphere.
struct Proxy {
    double radius = 0;               // m, > 0
    std::uint32_t first_sphere = 0;  // index into Snapshot::proxy_spheres
    std::uint32_t sphere_count = 0;

    constexpr bool operator==(const Proxy&) const = default;
};

// One sphere of a compound proxy, fixed to its owner's body.
struct ProxySphere {
    Vec3 center{};      // m, body axes, from the body origin
    double radius = 0;  // m, > 0

    constexpr bool operator==(const ProxySphere&) const = default;
};

// Capacities a Workspace is bound for. All of these are counts the host controls; no tick is
// ever rejected because a scene became crowded.
struct Limits {
    std::uint32_t agents = 0;         // Snapshot::agents.size(), every flight state; <= max_agents
    std::uint32_t groups = 0;         // Snapshot::groups.size(); <= max_groups
    std::uint32_t contacts = 0;       // Snapshot::contacts.size()
    std::uint32_t proxy_spheres = 0;  // Snapshot::proxy_spheres.size()
    // Release B. Both stay 0 in a host without sockets, and cost nothing then.
    std::uint32_t sockets = 0;  // Snapshot::sockets.size()
    // Agents that have to do with a socket on one tick: those with a DockingCommand other than
    // None, those that name a socket and are not Excluded, and those Memory still has in a
    // corridor. The number of agents is always enough.
    std::uint32_t docking = 0;  // <= agents

    constexpr bool operator==(const Limits&) const = default;
};

}  // namespace flightweave
