// Caller-provided scratch memory, and the per-tick reports that live in it.
//
// The library never allocates. The host reserves one block per world at start-up, binds a
// Workspace to it, and passes it to every step(). Nothing in a Workspace influences results:
// it carries no state from tick to tick except the reports of the last step, so one Workspace
// may serve several worlds in turn, and separate worlds may step on separate threads with
// separate Workspaces.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/config.h"
#include "flightweave/debug.h"
#include "flightweave/report.h"
#include "flightweave/types.h"

namespace flightweave {

// The published size of the scratch block: a fixed part plus a fixed number of bytes per
// agent, group, contact, proxy sphere, socket and docking agent. It never depends on how
// crowded a scene is.
// (The internal layout is checked against these budgets at compile time.)
inline constexpr std::size_t workspace_bytes_fixed = 4096;
inline constexpr std::size_t workspace_bytes_per_agent = 3072;
inline constexpr std::size_t workspace_bytes_per_group = 768;
inline constexpr std::size_t workspace_bytes_per_contact = 384;
inline constexpr std::size_t workspace_bytes_per_proxy_sphere = 64;
inline constexpr std::size_t workspace_bytes_per_socket = 128;
inline constexpr std::size_t workspace_bytes_per_docking = 1024;

constexpr std::size_t workspace_bytes(const Limits& limits) {
    return workspace_bytes_fixed + workspace_bytes_per_agent * limits.agents +
           workspace_bytes_per_group * limits.groups +
           workspace_bytes_per_contact * limits.contacts +
           workspace_bytes_per_proxy_sphere * limits.proxy_spheres +
           workspace_bytes_per_socket * limits.sockets +
           workspace_bytes_per_docking * limits.docking;
}

namespace detail {
struct WorkspaceAccess;
}

class Workspace {
public:
    // Unbound: step() rejects with Problem::WorkspaceUnbound.
    Workspace() = default;

    // Lays the workspace out in `storage` for snapshots within `limits`. Any alignment will
    // do. Returns false and stays unbound if storage.size() < workspace_bytes(limits), or if
    // limits.agents > max_agents, limits.groups > max_groups or limits.docking > max_agents. The
    // storage must outlive every step() that uses this Workspace; binding again discards the
    // reports.
    FLIGHTWEAVE_API bool bind(std::span<std::byte> storage, const Limits& limits);

    bool bound() const { return storage_ != nullptr; }
    const Limits& limits() const { return limits_; }

    // Reports of the last COMMITTED step on this workspace; a rejected step leaves them as
    // they were. One report per group in the snapshot, ascending id.
    std::span<const GroupReport> group_reports() const { return {reports_, report_count_}; }
    // Membership changes of that step: Disappeared first (ascending agent id), then the
    // others by ascending agent id, then Retargeted by ascending group id.
    std::span<const Event> events() const { return {events_, event_count_}; }

    // Optional debug detail. `sink` is the host's own storage and must outlive the steps.
    // With `only` set, records are written for that agent alone. An empty sink turns debug
    // off, which is the default.
    void set_debug_sink(std::span<AgentDebug> sink, Id only = no_id) {
        debug_ = sink.data();
        debug_capacity_ = static_cast<std::uint32_t>(sink.size());
        debug_count_ = 0;
        debug_dropped_ = 0;
        debug_only_ = only;
    }
    // Records of the last committed step, ascending id, and how many did not fit.
    std::span<const AgentDebug> debug() const { return {debug_, debug_count_}; }
    std::uint32_t debug_dropped() const { return debug_dropped_; }

private:
    friend struct detail::WorkspaceAccess;

    std::byte* storage_ = nullptr;
    std::size_t size_ = 0;
    Limits limits_{};
    GroupReport* reports_ = nullptr;
    std::uint32_t report_count_ = 0;
    Event* events_ = nullptr;
    std::uint32_t event_count_ = 0;
    AgentDebug* debug_ = nullptr;
    std::uint32_t debug_capacity_ = 0;
    std::uint32_t debug_count_ = 0;
    std::uint32_t debug_dropped_ = 0;
    Id debug_only_ = no_id;
};

}  // namespace flightweave
