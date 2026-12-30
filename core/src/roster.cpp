// Module "roster", release B: from the snapshot to the table and from its answer to reasons.
// Contracts are in roster.h.
#include "roster.h"

#include <cstddef>
#include <cstdint>
#include <new>

#include "canonical.h"
#include "checks.h"
#include "dock.h"
#include "socket.h"
#include "travel.h"

namespace flightweave::detail {

namespace {

inline constexpr std::size_t most_sockets = std::size_t{1} << 20;

// `count` objects of T at the front of [cursor, end), aligned and default-constructed; an empty
// span, with the cursor left where it is, if they do not fit.
template <typename T>
std::span<T> carve_from(std::byte*& cursor, std::byte* end, std::size_t count) {
    if (cursor == nullptr || count == 0) return {};
    const std::size_t off = reinterpret_cast<std::uintptr_t>(cursor) % alignof(T);
    const std::size_t padding = off == 0 ? 0 : alignof(T) - off;
    const std::size_t room = static_cast<std::size_t>(end - cursor);
    if (padding > room || count > (room - padding) / sizeof(T)) return {};
    std::byte* const at = cursor + padding;
    T* first = nullptr;
    for (std::size_t k = 0; k < count; ++k) {
        T* const made = ::new (static_cast<void*>(at + k * sizeof(T))) T{};
        if (k == 0) first = made;
    }
    cursor = at + count * sizeof(T);
    return {first, count};
}

// What call_roster() places, per socket, per agent and once: assign_bytes() has to cover it.
inline constexpr std::size_t row_bytes =
        2 * sizeof(std::int64_t) + sizeof(std::int64_t) + 4 * sizeof(double) +
        10 * sizeof(std::uint32_t);
inline constexpr std::size_t column_bytes =
        2 * sizeof(std::int64_t) + 3 * sizeof(std::uint32_t) + sizeof(Entrant);
inline constexpr std::size_t roster_arrays = 24;
static_assert(row_bytes <= 96 && column_bytes <= 96);
static_assert(alignof(std::int64_t) <= 8 && alignof(double) <= 8 && alignof(Entrant) <= 8);
static_assert(assign_bytes(0, 0) >= roster_arrays * 8);
static_assert(assign_bytes(1, 1) - assign_bytes(0, 1) - assign_bytes(1, 0) + assign_bytes(0, 0) ==
              sizeof(std::int32_t));

bool locked_in_socket(const Agent& agent) {
    return agent.state == FlightState::Excluded && agent.docking.socket != no_id;
}

bool takes_part(const Agent& agent) {
    return locked_in_socket(agent) || agent.docking.seeking || agent.docking.pinned ||
           agent.docking.command == DockingCommand::Approach;
}

// Active, with authority and a pilot in control: what resolve.cpp calls guided.
bool can_be_sent(const Agent& agent) {
    return agent.state == FlightState::Active && agent.ability.authority > 0 &&
           agent.feedback.status != PilotStatus::NoControl;
}

bool is_shut(const Socket& socket) { return socket.state != SocketState::Open; }

// Milliseconds, rounded to the nearest, at most `limit`.
std::int64_t milliseconds(double seconds, std::int64_t limit) {
    const double value = seconds * 1000.0;
    if (!(value < static_cast<double>(limit))) return limit;
    return static_cast<std::int64_t>(value + 0.5);
}

// The row of socket `id`, or npos.
std::uint32_t row_of(const Snapshot& world, const Roster& roster, Id id) {
    std::size_t low = 0;
    std::size_t high = roster.sockets.size();
    while (low < high) {
        const std::size_t middle = low + (high - low) / 2;
        if (world.sockets[roster.sockets[middle]].id < id) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    return low < roster.sockets.size() && world.sockets[roster.sockets[low]].id == id
                   ? static_cast<std::uint32_t>(low)
                   : npos;
}

// The column of agent `id`, or npos.
std::uint32_t column_of(const Snapshot& world, const Roster& roster, Id id) {
    std::size_t low = 0;
    std::size_t high = roster.agents.size();
    while (low < high) {
        const std::size_t middle = low + (high - low) / 2;
        if (world.agents[roster.agents[middle].agent].id < id) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    return low < roster.agents.size() && world.agents[roster.agents[low].agent].id == id
                   ? static_cast<std::uint32_t>(low)
                   : npos;
}

const DockMemory* dock_of(const Memory& memory, Id agent) {
    const std::uint32_t at = find_dock_memory(memory, agent);
    return at != npos ? &memory.docks[at] : nullptr;
}

// --- 1 ----------------------------------------------------------------------------------

// The problem check(item, out) finds first in the lowest id. The ids are distinct by now.
template <class T, class Check>
void check_lowest(std::span<const T> items, Check&& check, Validation& out) {
    const T* lowest = nullptr;
    for (const T& item : items) {
        if (lowest != nullptr && item.id > lowest->id) continue;
        Validation one;
        check(item, one);
        if (one.count > 0) lowest = &item;
    }
    if (lowest != nullptr) check(*lowest, out);
}

// The lowest socket that two agents are locked in, or no_id.
Id locked_twice(std::span<const Agent> agents) {
    Id lowest = no_id;
    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (!locked_in_socket(agents[i]) || agents[i].docking.socket >= lowest) continue;
        for (std::size_t j = 0; j < i; ++j) {
            if (locked_in_socket(agents[j]) &&
                agents[j].docking.socket == agents[i].docking.socket) {
                lowest = agents[i].docking.socket;
                break;
            }
        }
    }
    return lowest;
}

void check_policy(const MatchPolicy& policy, Validation& out) {
    bool number = is_finite(policy.keep_price) && is_finite(policy.empty_price) &&
                  (is_finite(policy.cruise_speed) || policy.cruise_speed == infinity);
    bool range = policy.keep_price >= 0 && policy.keep_price <= 1e5 && policy.empty_price >= 0 &&
                 policy.empty_price <= 1e5 && policy.cruise_speed > 0;
    for (const PairCost& pair : policy.pairs) {
        if (is_finite(pair.seconds) || pair.seconds == infinity) {
            range = range && pair.seconds >= 0;
        } else {
            number = false;
        }
    }
    if (!number) {
        report(out, Problem::NotFinite, Entity::Config, no_id);
    } else if (!range) {
        report(out, Problem::ConfigOutOfRange, Entity::Config, no_id);
    }
}

// Clock::dt, the settings and Memory: everything that is not an entity.
void check_frame(const Snapshot& world, const Config& config, const Memory& memory,
                 const MatchPolicy& policy, Validation& out) {
    const double dt = world.clock.dt;
    if (!is_finite(dt)) {
        report(out, Problem::NotFinite, Entity::Clock, no_id);
    } else if (!(dt > 0)) {
        report(out, Problem::DtNotPositive, Entity::Clock, no_id);
    }
    check_config(config, dt, out);
    check_policy(policy, out);
    if (memory.version != memory_version || memory.agent_count > max_agents ||
        memory.group_count > max_groups || memory.dock_count > max_agents) {
        report(out, Problem::MemoryVersionMismatch, Entity::Memory, no_id);
    }
}

void check_entities(const Snapshot& world, std::span<std::byte> scratch, Validation& out) {
    {
        std::byte* cursor = scratch.data();
        std::byte* const end = scratch.data() + scratch.size();
        const std::span<std::uint32_t> agents =
                carve_from<std::uint32_t>(cursor, end, world.agents.size());
        const std::span<std::uint32_t> groups =
                carve_from<std::uint32_t>(cursor, end, world.groups.size());
        const std::span<std::uint32_t> sockets =
                carve_from<std::uint32_t>(cursor, end, world.sockets.size());
        const std::span<std::uint32_t> contacts =
                carve_from<std::uint32_t>(cursor, end, world.contacts.size());
        check_ids(world, agents, groups, contacts, out, Thoroughness::Exact, sockets);
    }
    if (const Id twice = locked_twice(world.agents); twice != no_id) {
        report(out, Problem::SocketLockedTwice, Entity::Socket, twice);
    }
    if (out.count > 0) return;
    const double dt = world.clock.dt;
    check_lowest(world.agents,
                 [&](const Agent& agent, Validation& to) { check_agent(agent, world, dt, to); },
                 out);
    check_lowest(world.groups,
                 [&](const Group& group, Validation& to) { check_group(group, world, to); }, out);
    check_lowest(world.contacts,
                 [&](const Contact& contact, Validation& to) {
                     check_contact(contact, world, to);
                 },
                 out);
    check_lowest(world.sockets,
                 [](const Socket& socket, Validation& to) { check_socket(socket, to); }, out);
    for (std::size_t k = 0; k < world.waypoints.size() && out.count == 0; ++k) {
        check_waypoint(world.waypoints[k], static_cast<std::uint32_t>(k), out);
    }
    for (std::size_t k = 0; k < world.proxy_spheres.size() && out.count == 0; ++k) {
        check_proxy_sphere(world.proxy_spheres[k], static_cast<std::uint32_t>(k), out);
    }
}

bool refuse(AssignResult& result, AssignStatus status, const ProblemReport& first) {
    result.status = status;
    result.problem = first.problem;
    result.offending_kind = first.entity;
    result.offending_id = first.id;
    return false;
}

std::uint32_t count_up_to(std::size_t count) {
    return count < 0xffffffffu ? static_cast<std::uint32_t>(count) : 0xffffffffu;
}

// --- 3 ----------------------------------------------------------------------------------

// Who owns each row, and how large he is without the agent the estimate is for.
void resolve_reach(const Snapshot& world, Roster& roster) {
    Reach& reach = roster.reach;
    const std::size_t seats = roster.sockets.size();
    for (std::size_t s = 0; s < seats; ++s) {
        const Id owner = world.sockets[roster.sockets[s]].owner;
        reach.first[s] = static_cast<std::uint32_t>(s);
        reach.owner[s] = npos;
        for (std::size_t before = 0; before < s; ++before) {
            if (world.sockets[roster.sockets[before]].owner == owner) {
                reach.first[s] = static_cast<std::uint32_t>(before);
                reach.owner[s] = reach.owner[before];
                break;
            }
        }
        if (reach.first[s] != s) continue;
        for (std::size_t c = 0; c < world.contacts.size(); ++c) {
            if (world.contacts[c].id == owner) {
                reach.owner[s] = static_cast<std::uint32_t>(c);
                reach.fixed[s] = world.contacts[c].proxy.radius;
                break;
            }
        }
    }
    for (std::size_t s = 0; s < seats; ++s) {
        const std::uint32_t column = roster.settled_agent[s];
        if (column == no_match || roster.agents[column].settled != MatchReason::Locked) continue;
        const Agent& agent = world.agents[roster.agents[column].agent];
        const double needed = length(seat_origin(shape_of_socket(world.sockets[roster.sockets[s]]),
                                                 agent.control_point)) +
                              agent.proxy.radius;
        double& fixed = reach.fixed[reach.first[s]];
        if (needed > fixed) fixed = needed;
    }
}

// How far from each owner's centre `agent` would sit in each of its sockets.
void measure_seats(const Snapshot& world, const Agent& agent, Roster& roster) {
    Reach& reach = roster.reach;
    const std::size_t seats = roster.sockets.size();
    for (std::size_t s = 0; s < seats; ++s) {
        reach.farthest[s] = 0;
        reach.second[s] = 0;
        reach.farthest_row[s] = npos;
    }
    for (std::size_t s = 0; s < seats; ++s) {
        const double at = length(seat_origin(shape_of_socket(world.sockets[roster.sockets[s]]),
                                             agent.control_point));
        reach.seat[s] = at;
        const std::uint32_t first = reach.first[s];
        if (reach.farthest_row[first] == npos || at > reach.farthest[first]) {
            reach.second[first] = reach.farthest[first];
            reach.farthest[first] = at;
            reach.farthest_row[first] = static_cast<std::uint32_t>(s);
        } else if (at > reach.second[first]) {
            reach.second[first] = at;
        }
    }
}

// arrival_alone() of `agent`, for whom measure_seats() was called last, to row `s`.
double estimate(const Snapshot& world, const Config& config, const Memory& memory,
                const MatchPolicy& policy, const Roster& roster, const Agent& agent,
                std::size_t s) {
    const Reach& reach = roster.reach;
    if (reach.owner[s] == npos) return infinity;
    const std::uint32_t first = reach.first[s];
    const bool alone = reach.farthest_row[first] == s;
    const double others = (alone ? reach.second[first] : reach.farthest[first]);
    double full = reach.fixed[first];
    if (others > 0 && others + agent.proxy.radius > full) full = others + agent.proxy.radius;
    return arrival_alone(agent, world.sockets[roster.sockets[s]], world.contacts[reach.owner[s]],
                         full, dock_of(memory, agent.id), config, policy.cruise_speed,
                         world.clock.dt);
}

bool settled_for_good(MatchReason reason) {
    return reason == MatchReason::Locked || reason == MatchReason::InCorridor ||
           reason == MatchReason::Pinned || reason == MatchReason::NotAvailable;
}

}  // namespace

bool admit(const Snapshot& world, const Config& config, const Memory& memory,
           const MatchPolicy& policy, std::span<std::byte> scratch, std::size_t matches,
           std::size_t seats, AssignResult& result) {
    std::size_t entrants = 0;
    for (const Agent& agent : world.agents) {
        if (takes_part(agent)) ++entrants;
    }
    result.required_matches = count_up_to(entrants);
    result.required_seats = count_up_to(world.sockets.size());
    result.required_scratch_bytes = assign_bytes(result.required_matches, result.required_seats);

    Validation found;
    check_frame(world, config, memory, policy, found);
    if (found.count > 0) return refuse(result, AssignStatus::InvalidInput, found.problems[0]);
    if (world.agents.size() > max_agents) {
        return refuse(result, AssignStatus::CapacityExceeded,
                      {Problem::TooManyAgents, Entity::Memory, no_id});
    }
    if (world.sockets.size() > most_sockets) {
        return refuse(result, AssignStatus::CapacityExceeded,
                      {Problem::None, Entity::Socket, no_id});
    }
    check_entities(world, scratch, found);
    if (found.count > 0) return refuse(result, AssignStatus::InvalidInput, found.problems[0]);
    if (scratch.size() < result.required_scratch_bytes) {
        return refuse(result, AssignStatus::CapacityExceeded,
                      {Problem::WorkspaceTooSmall, Entity::Workspace, no_id});
    }
    if (matches < entrants || seats < world.sockets.size()) {
        return refuse(result, AssignStatus::CapacityExceeded,
                      {Problem::OutputTooSmall, Entity::Output, no_id});
    }
    return true;
}

Roster call_roster(const Snapshot& world, const Memory& memory, std::span<std::byte> scratch) {
    std::size_t agents = 0;
    for (const Agent& agent : world.agents) {
        if (takes_part(agent)) ++agents;
    }
    const std::size_t seats = world.sockets.size();

    Roster roster;
    std::byte* cursor = scratch.data();
    std::byte* const end = scratch.data() + scratch.size();
    const auto longs = [&](std::size_t n) { return carve_from<std::int64_t>(cursor, end, n); };
    const auto reals = [&](std::size_t n) { return carve_from<double>(cursor, end, n); };
    const auto words = [&](std::size_t n) { return carve_from<std::uint32_t>(cursor, end, n); };
    // roster_arrays of them, each with up to seven bytes of padding in front.
    roster.space.seat_potential = longs(seats);
    roster.space.seat_distance = longs(seats);
    roster.price = longs(seats);
    roster.space.agent_potential = longs(agents);
    roster.space.distance = longs(agents);
    roster.reach.fixed = reals(seats);
    roster.reach.seat = reals(seats);
    roster.reach.farthest = reals(seats);
    roster.reach.second = reals(seats);
    roster.agents = carve_from<Entrant>(cursor, end, agents);
    roster.sockets = words(seats);
    roster.settled_agent = words(seats);
    roster.keeper = words(seats);
    roster.agent_of = words(seats);
    roster.space.tree = words(seats);
    roster.space.next = words(seats);
    roster.space.seat_mark = words(seats);
    roster.reach.owner = words(seats);
    roster.reach.first = words(seats);
    roster.reach.farthest_row = words(seats);
    roster.seat_of = words(agents);
    roster.space.from = words(agents);
    roster.space.agent_mark = words(agents);
    roster.cost = carve_from<std::int32_t>(cursor, end, seats * agents);

    order_by_id(world.sockets, roster.sockets);
    // By insertion: at most max_agents of them, and hosts keep them in order as a rule.
    std::size_t count = 0;
    for (std::size_t i = 0; i < world.agents.size(); ++i) {
        if (!takes_part(world.agents[i])) continue;
        std::size_t at = count++;
        while (at > 0 && world.agents[roster.agents[at - 1].agent].id > world.agents[i].id) {
            roster.agents[at] = roster.agents[at - 1];
            --at;
        }
        roster.agents[at].agent = static_cast<std::uint32_t>(i);
    }
    for (std::size_t s = 0; s < seats; ++s) {
        roster.settled_agent[s] = no_match;
        roster.keeper[s] = no_match;
    }

    // Agent by agent: who is latched and who cannot be sent anywhere.
    for (std::size_t a = 0; a < agents; ++a) {
        Entrant& entrant = roster.agents[a];
        const Agent& agent = world.agents[entrant.agent];
        const std::uint32_t row = row_of(world, roster, agent.docking.socket);
        if (locked_in_socket(agent)) {
            entrant.settled = MatchReason::Locked;
            entrant.committed = row;
            if (row != npos) roster.settled_agent[row] = static_cast<std::uint32_t>(a);
        } else if (!can_be_sent(agent)) {
            entrant.settled = MatchReason::NotAvailable;
        } else if (agent.docking.command == DockingCommand::Approach) {
            entrant.committed = row;
        }
    }
    // Seat by seat, the better claim first; ascending columns, so the lowest id is the first.
    const auto claim = [&](MatchReason reason, auto&& has_claim) {
        for (std::size_t a = 0; a < agents; ++a) {
            Entrant& entrant = roster.agents[a];
            if (entrant.settled != MatchReason::New) continue;
            const Agent& agent = world.agents[entrant.agent];
            if (!has_claim(agent)) continue;
            const std::uint32_t row = row_of(world, roster, agent.docking.socket);
            if (row != npos && roster.settled_agent[row] == no_match) {
                roster.settled_agent[row] = static_cast<std::uint32_t>(a);
                entrant.settled = reason;
            }
        }
    };
    const auto in_its_corridor = [&](const Agent& agent) {
        const DockMemory* const dock = dock_of(memory, agent.id);
        return dock != nullptr && agent.docking.command == DockingCommand::Approach &&
               agent.docking.socket != no_id && dock->socket == agent.docking.socket &&
               (dock->stage == DockStage::Inside || dock->stage == DockStage::Leaving);
    };
    const auto is_pinned = [](const Agent& agent) { return agent.docking.pinned; };
    claim(MatchReason::InCorridor, in_its_corridor);
    claim(MatchReason::Pinned, is_pinned);
    for (std::size_t a = 0; a < agents; ++a) {
        Entrant& entrant = roster.agents[a];
        if (entrant.settled != MatchReason::New) continue;
        const Agent& agent = world.agents[entrant.agent];
        if (agent.docking.pinned) {
            entrant.settled = MatchReason::PinUnusable;
        } else if (in_its_corridor(agent)) {
            entrant.settled = MatchReason::SeatLost;
        }
    }
    return roster;
}

void fill_table(const Snapshot& world, const Config& config, const Memory& memory,
                const MatchPolicy& policy, Roster& roster) {
    const std::size_t seats = roster.sockets.size();
    const std::size_t agents = roster.agents.size();
    const std::int64_t keep = milliseconds(policy.keep_price, max_pair_cost);
    const std::int64_t limit = std::int64_t{max_pair_cost} - keep;
    resolve_reach(world, roster);

    // Who may sit where, by what is written down about both.
    for (std::size_t s = 0; s < seats; ++s) {
        const Socket& socket = world.sockets[roster.sockets[s]];
        const bool usable = roster.settled_agent[s] == no_match && roster.reach.owner[s] != npos;
        for (std::size_t a = 0; a < agents; ++a) {
            const Entrant& entrant = roster.agents[a];
            const std::uint64_t traits = world.agents[entrant.agent].docking.traits;
            const bool fits = usable && !settled_for_good(entrant.settled) &&
                              (socket.needs & ~traits) == 0 &&
                              (!is_shut(socket) || entrant.committed == s);
            roster.cost[s * agents + a] = fits ? 0 : forbidden_pair;
        }
    }
    // What the host says about pairs: of several entries the largest, which `forbidden_pair` is.
    for (const PairCost& pair : policy.pairs) {
        const std::uint32_t s = row_of(world, roster, pair.socket);
        const std::uint32_t a = column_of(world, roster, pair.agent);
        if (s == npos || a == npos) continue;
        std::int32_t& cost = roster.cost[s * agents + a];
        const std::int32_t extra =
                pair.seconds == infinity
                        ? forbidden_pair
                        : static_cast<std::int32_t>(milliseconds(pair.seconds, limit));
        if (extra > cost) cost = extra;
    }
    // How long it takes.
    for (std::size_t a = 0; a < agents; ++a) {
        const Entrant& entrant = roster.agents[a];
        if (settled_for_good(entrant.settled)) continue;
        const Agent& agent = world.agents[entrant.agent];
        measure_seats(world, agent, roster);
        for (std::size_t s = 0; s < seats; ++s) {
            std::int32_t& cost = roster.cost[s * agents + a];
            if (cost == forbidden_pair) continue;
            const double arrival = estimate(world, config, memory, policy, roster, agent, s);
            if (!is_finite(arrival)) {
                cost = forbidden_pair;
                continue;
            }
            std::int64_t sum = cost + milliseconds(arrival, limit);
            if (sum > limit) sum = limit;
            if (entrant.committed != s) sum += keep;
            cost = static_cast<std::int32_t>(sum);
        }
    }
    // A shut seat belongs to the first of those committed to it that may have it. He goes to an
    // open required seat or stays.
    for (std::size_t s = 0; s < seats; ++s) {
        const Socket& socket = world.sockets[roster.sockets[s]];
        if (!is_shut(socket)) {
            roster.price[s] = roster.settled_agent[s] != no_match ? 0
                              : socket.required
                                      ? required_price
                                      : milliseconds(policy.empty_price, max_pair_cost) + keep;
            continue;
        }
        std::uint32_t keeper = no_match;
        for (std::size_t a = 0; a < agents; ++a) {
            std::int32_t& cost = roster.cost[s * agents + a];
            if (cost == forbidden_pair) continue;
            // One who lost another claim is committed elsewhere; everybody here is New.
            if (keeper == no_match) {
                keeper = static_cast<std::uint32_t>(a);
            } else {
                cost = forbidden_pair;
            }
        }
        roster.keeper[s] = keeper;
        roster.price[s] = keeper != no_match ? shut_price : 0;
        if (keeper == no_match) continue;
        for (std::size_t other = 0; other < seats; ++other) {
            const Socket& elsewhere = world.sockets[roster.sockets[other]];
            if (!is_shut(elsewhere) && !elsewhere.required) {
                roster.cost[other * agents + keeper] = forbidden_pair;
            }
        }
    }
}

void explain(const Snapshot& world, const Config& config, const Memory& memory,
             const MatchPolicy& policy, Roster& roster, std::span<Match> matches,
             std::span<Seat> seats, AssignResult& result) {
    const std::size_t rows = roster.sockets.size();
    const std::size_t columns = roster.agents.size();
    for (std::size_t s = 0; s < rows; ++s) {
        const Socket& socket = world.sockets[roster.sockets[s]];
        const std::uint32_t settled = roster.settled_agent[s];
        const std::uint32_t column = settled != no_match ? settled : roster.agent_of[s];
        Seat seat;
        seat.socket = socket.id;
        if (column != no_match) seat.agent = world.agents[roster.agents[column].agent].id;
        if (settled != no_match && roster.agents[settled].settled == MatchReason::Locked) {
            seat.reason = SeatReason::Locked;
        } else if (roster.reach.owner[s] == npos) {
            seat.reason = SeatReason::OwnerMissing;
        } else if (socket.state == SocketState::Occupied) {
            seat.reason = SeatReason::Occupied;
        } else if (socket.state == SocketState::Closed) {
            seat.reason = SeatReason::Closed;
        } else if (column != no_match) {
            seat.reason = SeatReason::Matched;
        } else {
            seat.reason = SeatReason::NoEligibleAgent;
            for (std::size_t a = 0; a < columns; ++a) {
                if (roster.cost[s * columns + a] != forbidden_pair) {
                    seat.reason =
                            socket.required ? SeatReason::TooFewAgents : SeatReason::LeftEmpty;
                    break;
                }
            }
        }
        seat.missing = socket.required && seat.reason != SeatReason::Matched &&
                       seat.reason != SeatReason::Locked;
        if (socket.required) ++result.required;
        if (seat.missing) ++result.required_missing;
        seats[s] = seat;
    }
    for (std::size_t a = 0; a < columns; ++a) {
        const Entrant& entrant = roster.agents[a];
        const Agent& agent = world.agents[entrant.agent];
        Match match;
        match.agent = agent.id;
        match.reason = entrant.settled;
        std::uint32_t row = npos;
        if (entrant.settled == MatchReason::Locked) {
            match.socket = agent.docking.socket;  // also if the snapshot does not have it
            match.arrival_alone = 0;
        } else if (entrant.settled == MatchReason::InCorridor ||
                   entrant.settled == MatchReason::Pinned) {
            row = row_of(world, roster, agent.docking.socket);
        } else if (roster.seat_of[a] != no_match) {
            row = roster.seat_of[a];
            if (entrant.settled == MatchReason::New) {
                match.reason = entrant.committed == row    ? MatchReason::Kept
                               : entrant.committed != npos ? MatchReason::Moved
                                                           : MatchReason::New;
            }
        } else if (entrant.settled == MatchReason::New) {
            match.reason = MatchReason::NotEligible;
            for (std::size_t s = 0; s < rows; ++s) {
                if (roster.cost[s * columns + a] == forbidden_pair) continue;
                match.reason = MatchReason::NoSocketLeft;
                if (seats[s].reason == SeatReason::LeftEmpty) {
                    match.reason = MatchReason::NotWorthIt;
                    break;
                }
            }
        }
        if (row != npos) {
            match.socket = world.sockets[roster.sockets[row]].id;
            measure_seats(world, agent, roster);
            match.arrival_alone = estimate(world, config, memory, policy, roster, agent, row);
        }
        if (match.socket != no_id) ++result.matched;
        matches[a] = match;
    }
    for (std::size_t s = 0; s < rows; ++s) {
        if (seats[s].reason != SeatReason::TooFewAgents) continue;
        least_cause(roster.cost, static_cast<std::uint32_t>(s), roster.seat_of, roster.space);
        for (std::size_t k = 0; k < rows; ++k) seats[k].in_cause = roster.space.seat_mark[k] != 0;
        for (std::size_t k = 0; k < columns; ++k) {
            matches[k].in_cause = roster.space.agent_mark[k] != 0;
        }
        break;
    }
    result.match_count = static_cast<std::uint32_t>(columns);
    result.seat_count = static_cast<std::uint32_t>(rows);
    result.feasible = result.required_missing == 0;
    result.status = result.feasible ? AssignStatus::Feasible : AssignStatus::Infeasible;
}

}  // namespace flightweave::detail
