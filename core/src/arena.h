// Internal. How a Workspace's storage is laid out for one tick.
//
// The layout is a pure function of the snapshot's counts. Nothing in it is sized by how
// crowded the scene is: there is no neighbour pool and no pair list, so no tick can run out
// of scratch memory for reasons the host does not control.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/debug.h"
#include "flightweave/report.h"
#include "flightweave/workspace.h"
#include "model.h"

namespace flightweave::detail {

struct Arena {
    // order[k] = input index of the entity with the k-th smallest id.
    std::span<std::uint32_t> agent_order;
    std::span<std::uint32_t> group_order;
    std::span<std::uint32_t> contact_order;
    std::span<std::uint32_t> decision_order;  // indices into `agents`
    std::span<AgentView> agents;
    std::span<GroupView> groups;
    std::span<ContactView> contacts;
    std::span<Path> contingency;          // per agent
    std::span<Path> intent;               // per agent
    std::span<PathBounds> contingency_bounds;  // per agent
    std::span<PathBounds> intent_bounds;       // per agent
    std::span<std::uint8_t> decided;      // per agent
    std::span<Preference> preferences;    // per agent
    std::span<Decision> decisions;        // per agent
    std::span<ActiveBody> bodies;         // agents + contacts, reused by each agent in turn
    // Two per proxy sphere: room for the spheres of the two bodies of a pair in reference
    // axes (World::sphere_scratch). A range may be shared by bodies of different attitude,
    // so the rotated spheres belong to a (body, sphere) pair and are made when needed.
    std::span<SphereAt> spheres;
    // Release B: per socket, and per agent that has to do with one.
    std::span<std::uint32_t> socket_order;
    std::span<SocketView> sockets;
    std::span<DockView> docks;
    // Report storage. Written only once a tick is certain to commit.
    std::span<GroupReport> reports;       // per group
    std::span<Event> events;              // 3 per agent + 1 per group
};

// Events one tick can produce: Disappeared for every remembered agent (at most
// Limits::agents, checked), Appeared and Joined for every present one, Retargeted per group.
inline constexpr std::size_t events_per_agent = 3;
// Scratch spheres per proxy sphere of the snapshot: one for each body of a pair.
inline constexpr std::size_t spheres_per_proxy_sphere = 2;

// The published budgets of workspace.h cover the layout with room to spare for alignment.
static_assert(4 * sizeof(std::uint32_t) + sizeof(AgentView) + 2 * sizeof(Path) + 8 +
                      2 * sizeof(PathBounds) +
                      sizeof(Preference) + sizeof(Decision) + sizeof(ActiveBody) +
                      events_per_agent * sizeof(Event) <=
              workspace_bytes_per_agent);
static_assert(sizeof(std::uint32_t) + sizeof(GroupView) + sizeof(GroupReport) + sizeof(Event) <=
              workspace_bytes_per_group);
static_assert(sizeof(std::uint32_t) + sizeof(ContactView) + sizeof(ActiveBody) <=
              workspace_bytes_per_contact);
static_assert(sizeof(std::uint32_t) + sizeof(SocketView) <= workspace_bytes_per_socket);
static_assert(sizeof(DockView) <= workspace_bytes_per_docking);
static_assert(spheres_per_proxy_sphere * sizeof(SphereAt) <= workspace_bytes_per_proxy_sphere);

// The one door into Workspace's private state.
struct WorkspaceAccess {
    // Carves the storage `workspace` is bound to into the arrays of an Arena for a snapshot
    // with `counts` entities. Returns false if the workspace is unbound or bound for less.
    // Every array is aligned for its type; array contents are unspecified. Calling it does
    // not disturb the reports of the last committed step until the caller writes new ones.
    static bool layout(Workspace& workspace, const Limits& counts, Arena& arena);

    // Makes the first `reports` group reports and `events` events of the arena visible
    // through Workspace::group_reports() and events().
    static void publish(Workspace& workspace, const Arena& arena, std::uint32_t reports,
                        std::uint32_t events);

    // The host's debug sink (empty if debug is off) and filter.
    static std::span<AgentDebug> debug_sink(const Workspace& workspace);
    static Id debug_only(const Workspace& workspace);
    static void set_debug_counts(Workspace& workspace, std::uint32_t written,
                                 std::uint32_t dropped);
};

}  // namespace flightweave::detail
