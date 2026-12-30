// Internal. Input validation shared by validate() and step(). A snapshot that fails any
// check here is rejected before anything is written.
//
// WHAT IS REPORTED. One report per distinct (problem, entity, id): an agent with three
// non-finite numbers is one NotFinite report for that agent, a Config with five values out of
// range is one ConfigOutOfRange report, and an id that occurs four times is one DuplicateId
// report. Validation::count counts those reports. Within one entity the problems come in the
// order of the Problem enumeration.
//
// CANONICAL ORDER (check_snapshot; validate() is exactly that):
//   1. clock        the Clock's own numbers, then the clock against Memory
//   2. config
//   3. memory       version, and entry counts no Memory of this build could hold
//   4. capacity     TooManyAgents, TooManyGroups, then workspace and output
//   5. ids          duplicate ids ascending and InvalidId, for agents, groups, contacts,
//                   sockets; then SocketLockedTwice by ascending socket id
//   6. entities     agents, then groups, then contacts, then sockets, each by ascending id
//   7. arrays       waypoints, then proxy spheres, by index
//
// WHAT IS NOT A PROBLEM. An agent naming a group that is not in the snapshot, a frame anchor
// that is not in the snapshot (no_id included), Frame::valid == false, a stale Frame, an
// empty group, no agents at all: these are handled inside a committed tick.
//
// RULES APPLIED TO EVERY ENTITY.
//   - Every double is finite, used or not (an unused NaN could still reach a hash or a
//     copy), except the three documented to accept infinity: Waypoint::corridor_radius,
//     Waypoint::speed_cap and Style::cruise_speed.
//   - No magnitude exceeds max_magnitude. The library squares and multiplies what it is
//     given; numbers near the top of the double range would overflow into the infinities
//     and NaNs that validation exists to keep out. Reported as the entity's own OutOfRange
//     problem (a proxy sphere has none and reports ProxyRangeInvalid).
//   - A spacing, which the library divides by, is not below min_spacing (style.h): the
//     upper bound alone does not keep a quotient inside the double range.
//   - Enumerations hold one of their enumerators.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/validate.h"
#include "model.h"

namespace flightweave::detail {

// Largest magnitude accepted for any length, speed, acceleration, rate or time that has no
// tighter documented range. 1e12 m is several astronomical units, where a double resolves
// 0.1 mm: beyond it the inputs carry no usable precision anyway, and below it every product
// the library forms stays far inside the double range.
inline constexpr double max_magnitude = 1e12;

// How much the id and entity passes may cost when there is no order scratch and an array is
// not in ascending id order.
//   Exact    by selection, O(n^2), whatever the count: every duplicate id is found and the
//            reports are in the canonical order. What validate() does.
//   Bounded  by selection up to bounded_selection_limit entities of a kind. A larger array
//            is walked once in the order it is given: every entity is still checked, but
//            two entities that share an id are found (and their reports merged) only where
//            they are neighbours in the array, and the reports of that kind come in array
//            order. For step() when the Workspace cannot be laid out: the tick is rejected
//            for capacity whatever these passes find, capacity precedes them in the
//            canonical order, so Result::problem is the same; a bad number still makes the
//            status InvalidInput; only Result::problem_count can come out lower (a
//            duplicate not seen) or higher (an entity's problems reported once per copy).
enum class Thoroughness : std::uint8_t { Exact, Bounded };
// 2 * 1024^2 comparisons at most for a kind: about a millisecond.
inline constexpr std::size_t bounded_selection_limit = 1024;

// Appends a problem to `out` (keeping the first max_problems) and counts it.
void report(Validation& out, Problem problem, Entity entity, Id id);

// True for the problems that mean CapacityExceeded rather than InvalidInput.
bool is_capacity_problem(Problem problem);

// Clock against Memory: dt, tick, seed, frame revision, version, snapshot age, staleness.
//   Entity::Clock   NotFinite (dt or snapshot_age), DtNotPositive, DtChanged,
//                   TickNotIncreasing, SeedChanged, FrameMismatch, SnapshotAgeInvalid,
//                   SnapshotStale, LatencyTooLong (the snapshot age alone needs more than
//                   max_latency_ticks; agents then do not repeat it)
//   Entity::Memory  MemoryVersionMismatch: another version, or agent_count / group_count
//                   beyond max_agents / max_groups (a Memory this build cannot have written;
//                   reading it would run off its arrays)
// A Memory that is rejected is not interpreted: the four comparisons against it are skipped.
// A fresh Memory (started == false) accepts any tick, dt, seed and frame revision.
// DtChanged is only reported for a dt that is valid in itself.
void check_clock(const Clock& clock, const Config& config, const Memory& previous,
                 Validation& out);

// Every Config field against the ranges documented in settings.h. Entity::Config;
// NotFinite and/or ConfigOutOfRange. Selection::intent_time has `dt` as its lower bound
// (0 when dt itself is invalid, so a bad dt is not reported twice).
void check_config(const Config& config, double dt, Validation& out);

// One entity each. Ranges as documented in snapshot.h and style.h; every double finite
// unless the documentation allows infinity; orientation unit to 1e-6.
//
// check_agent: NotFinite, LatencyTooLong, OrientationNotUnit, RadiusNotPositive,
//   ProxyRangeInvalid, AbilityOutOfRange, AgentOutOfRange.
//   Ability: authority in [0, 1], response_time and command_latency >= 0. The three limits
//   (and the six axis limits when has_axis_limits) must be > 0 for an Active agent; for an
//   Uncontrolled or Excluded one, which is never planned for, 0 is accepted too.
//   LatencyTooLong: Active only, when (command_latency + snapshot_age) / dt exceeds
//   max_latency_ticks, the expression planning_limits() rounds up.
// check_group: NotFinite, OrientationNotUnit, WaypointRangeInvalid, GroupOutOfRange, and the
//   Style problems of check_style. The Frame pose (magnitudes, unit orientation, age >= 0)
//   is only range-checked when it is used, i.e. anchor_kind == None and valid; it must be
//   finite regardless.
// check_contact: NotFinite, OrientationNotUnit, RadiusNotPositive, ProxyRangeInvalid,
//   ContactOutOfRange.
// check_waypoint (Entity::Waypoint, id = index): NotFinite, WaypointOutOfRange.
// check_proxy_sphere (Entity::ProxySphere, id = index): NotFinite, RadiusNotPositive,
//   ProxyRangeInvalid (magnitude).
// check_style (Entity::Group, id = group): NotFinite, StyleOutOfRange.
void check_agent(const Agent& agent, const Snapshot& world, double dt, Validation& out);
void check_group(const Group& group, const Snapshot& world, Validation& out);
void check_contact(const Contact& contact, const Snapshot& world, Validation& out);
// check_socket (Entity::Socket): NotFinite, OrientationNotUnit, SocketOutOfRange. An owner that is
//   not in the snapshot is not a problem.
// check_agent also reports SocketOutOfRange for a docking.command that is not an enumerator. An
//   agent that names a socket the snapshot does not have is not a problem either.
void check_socket(const Socket& socket, Validation& out);
void check_waypoint(const Waypoint& waypoint, std::uint32_t index, Validation& out);
void check_proxy_sphere(const ProxySphere& sphere, std::uint32_t index, Validation& out);
void check_style(const Style& style, Id group, Validation& out);

// Duplicate and invalid ids. Needs no scratch memory beyond the caller's stack: it uses an
// in-place O(n log n) pass over `order` scratch when given one (order.size() == count), and
// an O(n^2) comparison when the span is empty (validate() without a workspace).
//
// A span of the right size is (re)filled with order_by_id, so on return it holds the
// canonical order whether or not the caller had sorted it. A span of any other size is not
// touched. Without scratch, an array that is already in ascending id order costs O(n).
// Per kind: one DuplicateId per id that occurs more than once, ascending, then one InvalidId
// if any entity of the kind has no_id (which is never also reported as a duplicate).
// `thoroughness` bounds the O(n^2) case (see Thoroughness).
void check_ids(const Snapshot& world, std::span<std::uint32_t> agent_order,
               std::span<std::uint32_t> group_order, std::span<std::uint32_t> contact_order,
               Validation& out, Thoroughness thoroughness = Thoroughness::Exact,
               std::span<std::uint32_t> socket_order = {});

// What a Workspace must be bound for to step this snapshot from this Memory, as counts:
// the snapshot's own, except that `agents` is at least previous.agent_count, because every
// remembered agent that is gone produces a Disappeared event and the event storage is sized
// by the agent count. (A Memory that check_clock rejects contributes nothing.) step() must
// lay its arena out for these counts, not for the bare snapshot counts. Counts beyond
// 2^32 - 1 saturate. `docking` is the number of agents with a DockingCommand other than None
// or, unless Excluded, a docking.socket, plus previous.dock_count, and never more than `agents`.
Limits required_limits(const Snapshot& world, const Memory& previous);

// Counts against Memory capacity; fills Validation::required*. Entity::Memory;
// TooManyAgents, TooManyGroups.
void check_capacity(const Snapshot& world, const Memory& previous, Validation& out);
// Counts against a workspace and an output of `output_capacity` slots. Fills
// Validation::required* like check_capacity. Entity::Workspace: WorkspaceUnbound, or
// WorkspaceTooSmall when any of its limits is below required_limits(). Entity::Output:
// OutputTooSmall when output_capacity < world.agents.size().
void check_storage(const Snapshot& world, const Memory& previous, const Workspace& scratch,
                   std::size_t output_capacity, Validation& out);

// Everything above in the canonical order at the top of this file: what validate() returns
// and what step() must reject on (out.problems[0] is the problem a rejected Result names).
// `scratch` may be null to leave the workspace and output checks out. The order spans are as
// for check_ids: scratch of exactly the entity count, or empty; with them the entity
// passes are O(n log n), without them O(n^2) unless the arrays are already in id order or
// `thoroughness` is Bounded, which makes them O(n) beyond bounded_selection_limit entities.
// MemoryAliased is the one problem this cannot see; step() checks it itself.
void check_snapshot(const Snapshot& world, const Config& config, const Memory& previous,
                    const Workspace* scratch, std::size_t output_capacity,
                    std::span<std::uint32_t> agent_order, std::span<std::uint32_t> group_order,
                    std::span<std::uint32_t> contact_order, Validation& out,
                    Thoroughness thoroughness = Thoroughness::Exact,
                    std::span<std::uint32_t> socket_order = {});

}  // namespace flightweave::detail
