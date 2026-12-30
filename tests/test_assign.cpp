// assign() as a whole: against exhaustive search over the rules of assign.h, every rule by itself,
// refusals, sizes, and with agents that fly.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flight_mini.h"
#include "flightweave/flightweave.h"
#include "socket.h"

using namespace flightweave;
using Catch::Approx;
namespace d = flightweave::detail;

namespace {

Agent drone(Id id, Vec3 position) {
    Agent agent;
    agent.id = id;
    agent.position = position;
    agent.proxy.radius = 3.3;
    agent.control_point = {0, 0, 1.67};
    agent.ability.max_speed = 14;
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 2;
    agent.ability.turn_rate = 0.3;
    agent.ability.turn_acceleration = 0.5;
    agent.docking.seeking = true;
    return agent;
}

Contact vessel(Id id, Vec3 position, double radius = 10) {
    Contact contact;
    contact.id = id;
    contact.position = position;
    contact.proxy.radius = radius;
    return contact;
}

// On the rim of a ball of 10 m, axis +x.
Socket seat_at(Id id, Id owner) {
    Socket socket;
    socket.id = id;
    socket.owner = owner;
    socket.position = {10, 0, 0};
    socket.axis = {1, 0, 0};
    const double half = std::sqrt(0.5);
    socket.orientation = {half, 0, -half, 0};
    return socket;
}

struct Scene {
    std::vector<Agent> agents;
    std::vector<Contact> contacts;
    std::vector<Socket> sockets;
    std::vector<PairCost> pairs;
    MatchPolicy policy;
    Config config;
    std::shared_ptr<Memory> memory = std::make_shared<Memory>();

    Snapshot snapshot() const {
        Snapshot world;
        world.clock.dt = 0.05;
        world.agents = agents;
        world.contacts = contacts;
        world.sockets = sockets;
        return world;
    }
    Agent& agent(Id id) {
        return *std::find_if(agents.begin(), agents.end(),
                             [&](const Agent& one) { return one.id == id; });
    }
    Socket& socket(Id id) {
        return *std::find_if(sockets.begin(), sockets.end(),
                             [&](const Socket& one) { return one.id == id; });
    }
    void commit(Id id, Id to) {
        agent(id).docking.socket = to;
        agent(id).docking.command = DockingCommand::Approach;
    }
    void lock(Id id, Id to) {
        agent(id).docking.socket = to;
        agent(id).state = FlightState::Excluded;
    }
    // Puts it into a corridor in Memory, entries ascending.
    void put_in_corridor(Id id, Id in, DockStage stage = DockStage::Inside) {
        DockMemory dock;
        dock.agent = id;
        dock.socket = in;
        dock.stage = stage;
        std::uint32_t at = memory->dock_count++;
        while (at > 0 && memory->docks[at - 1].agent > id) {
            memory->docks[at] = memory->docks[at - 1];
            --at;
        }
        memory->docks[at] = dock;
    }
};

struct Answer {
    AssignResult result;
    std::vector<Match> matches;
    std::vector<Seat> seats;

    const Match& match(Id agent) const {
        const Match* found = nullptr;
        for (const Match& one : matches) {
            if (found == nullptr && one.agent == agent) found = &one;
        }
        INFO("agent " << agent << " did not take part");
        REQUIRE(found != nullptr);
        return *found;
    }
    const Seat& seat(Id socket) const {
        const Seat* found = nullptr;
        for (const Seat& one : seats) {
            if (found == nullptr && one.socket == socket) found = &one;
        }
        INFO("no socket " << socket);
        REQUIRE(found != nullptr);
        return *found;
    }
    Id socket_of(Id agent) const { return match(agent).socket; }
    bool has(Id agent) const {
        return std::any_of(matches.begin(), matches.end(),
                           [&](const Match& one) { return one.agent == agent; });
    }
};

Answer ask(const Scene& scene, std::uint8_t rubbish = 0xa5) {
    Answer answer;
    MatchPolicy policy = scene.policy;
    policy.pairs = scene.pairs;
    std::vector<std::byte> scratch(
            assign_bytes(static_cast<std::uint32_t>(scene.agents.size()),
                         static_cast<std::uint32_t>(scene.sockets.size())),
            std::byte{rubbish});
    answer.matches.resize(scene.agents.size());
    answer.seats.resize(scene.sockets.size());
    answer.result = assign(scene.snapshot(), scene.config, *scene.memory, policy, scratch,
                           answer.matches, answer.seats);
    answer.matches.resize(answer.result.match_count);
    answer.seats.resize(answer.result.seat_count);
    return answer;
}

// True of every answer whatever the scene.
void check_consistent(const Scene& scene, const Answer& answer) {
    REQUIRE((answer.result.status == AssignStatus::Feasible ||
             answer.result.status == AssignStatus::Infeasible));
    REQUIRE(answer.result.feasible == (answer.result.status == AssignStatus::Feasible));
    REQUIRE(answer.result.feasible == (answer.result.required_missing == 0));
    REQUIRE(answer.seats.size() == scene.sockets.size());
    std::set<Id> taken;
    std::uint32_t matched = 0;
    for (std::size_t k = 0; k < answer.matches.size(); ++k) {
        const Match& match = answer.matches[k];
        if (k > 0) REQUIRE(answer.matches[k - 1].agent < match.agent);
        if (match.socket == no_id) continue;
        ++matched;
        REQUIRE(taken.insert(match.socket).second);
        for (const Seat& seat : answer.seats) {
            if (seat.socket == match.socket) REQUIRE(seat.agent == match.agent);
        }
    }
    REQUIRE(matched == answer.result.matched);
    std::uint32_t required = 0;
    std::uint32_t missing = 0;
    for (std::size_t k = 0; k < answer.seats.size(); ++k) {
        const Seat& seat = answer.seats[k];
        if (k > 0) REQUIRE(answer.seats[k - 1].socket < seat.socket);
        if (seat.agent != no_id) REQUIRE(answer.socket_of(seat.agent) == seat.socket);
        missing += seat.missing ? 1 : 0;
    }
    for (const Socket& socket : scene.sockets) required += socket.required ? 1 : 0;
    REQUIRE(required == answer.result.required);
    REQUIRE(missing == answer.result.required_missing);
}

// Two seats at two vessels 400 m apart, and a free drone near each: 1 at 101, 2 at 102.
Scene two_and_two() {
    Scene scene;
    scene.contacts = {vessel(201, {0, 0, 0}), vessel(202, {0, 400, 0})};
    scene.sockets = {seat_at(101, 201), seat_at(102, 202)};
    scene.agents = {drone(1, {60, 0, 0}), drone(2, {60, 400, 0})};
    return scene;
}

// ------------------------------------------------------------------------------------------
// The oracle: assign.h read word for word, by trying everything.

using Cost = std::tuple<int, int, std::int64_t>;  // empty required, taken from shut, ms

struct Oracle {
    std::vector<Id> sockets;    // ascending
    std::vector<Id> agent_of;   // per socket, no_id: empty
    Cost best{99, 99, 0};
    std::vector<std::pair<Id, MatchReason>> reasons;  // of the takers part, ascending
};

struct Solver {
    const Scene& scene;
    std::vector<const Agent*> agents;    // ascending
    std::vector<const Socket*> sockets;  // ascending
    std::vector<MatchReason> settled;    // New: nothing special
    std::vector<int> fixed;              // per socket, agent or -1
    std::vector<int> committed;          // per agent, socket or -1
    std::vector<int> keeper;             // per socket, agent or -1
    std::vector<std::vector<std::int64_t>> ms;  // [socket][agent], -1: never

    explicit Solver(const Scene& from) : scene(from) {
        for (const Agent& a : scene.agents) {
            if (a.docking.seeking || a.docking.pinned ||
                a.docking.command == DockingCommand::Approach ||
                (a.state == FlightState::Excluded && a.docking.socket != no_id)) {
                agents.push_back(&a);
            }
        }
        for (const Socket& s : scene.sockets) sockets.push_back(&s);
        const auto by_id = [](const auto* x, const auto* y) { return x->id < y->id; };
        std::sort(agents.begin(), agents.end(), by_id);
        std::sort(sockets.begin(), sockets.end(), by_id);
        settle();
        price();
    }

    int socket_index(Id id) const {
        for (std::size_t s = 0; s < sockets.size(); ++s) {
            if (sockets[s]->id == id) return static_cast<int>(s);
        }
        return -1;
    }

    // 3 locked, 2 in the corridor, 1 pinned, 0 none.
    int claim(const Agent& a) const {
        if (a.state == FlightState::Excluded) return a.docking.socket != no_id ? 3 : -1;
        if (a.state == FlightState::Uncontrolled || !(a.ability.authority > 0)) return -1;
        for (std::uint32_t k = 0; k < scene.memory->dock_count; ++k) {
            const DockMemory& dock = scene.memory->docks[k];
            if (dock.agent == a.id && dock.socket == a.docking.socket &&
                (dock.stage == DockStage::Inside || dock.stage == DockStage::Leaving) &&
                a.docking.command == DockingCommand::Approach) {
                return 2;
            }
        }
        return a.docking.pinned ? 1 : 0;
    }

    void settle() {
        settled.assign(agents.size(), MatchReason::New);
        committed.assign(agents.size(), -1);
        fixed.assign(sockets.size(), -1);
        std::vector<int> best(sockets.size(), 0);
        for (std::size_t a = 0; a < agents.size(); ++a) {
            const int mine = claim(*agents[a]);
            const int s = socket_index(agents[a]->docking.socket);
            if (mine < 0) settled[a] = MatchReason::NotAvailable;
            if (mine == 3) settled[a] = MatchReason::Locked;
            if (mine >= 0 && mine < 3 && agents[a]->docking.command == DockingCommand::Approach) {
                committed[a] = s;
            }
            if (s < 0 || mine <= 0) continue;
            if (mine > best[static_cast<std::size_t>(s)]) {
                best[static_cast<std::size_t>(s)] = mine;
                fixed[static_cast<std::size_t>(s)] = static_cast<int>(a);
            }
        }
        for (std::size_t a = 0; a < agents.size(); ++a) {
            const int mine = claim(*agents[a]);
            if (mine != 1 && mine != 2) continue;
            const int s = socket_index(agents[a]->docking.socket);
            const bool has = s >= 0 && fixed[static_cast<std::size_t>(s)] == static_cast<int>(a);
            settled[a] = has                          ? (mine == 2 ? MatchReason::InCorridor
                                                                   : MatchReason::Pinned)
                         : agents[a]->docking.pinned  ? MatchReason::PinUnusable
                                                      : MatchReason::SeatLost;
        }
    }

    bool out_of_it(std::size_t a) const {
        return settled[a] == MatchReason::Locked || settled[a] == MatchReason::InCorridor ||
               settled[a] == MatchReason::Pinned || settled[a] == MatchReason::NotAvailable;
    }

    // The time of a pair is what assign() itself says of the two alone in the world.
    void price() {
        ms.assign(sockets.size(), std::vector<std::int64_t>(agents.size(), -1));
        keeper.assign(sockets.size(), -1);
        for (std::size_t s = 0; s < sockets.size(); ++s) {
            for (std::size_t a = 0; a < agents.size(); ++a) {
                if (out_of_it(a) || (sockets[s]->needs & ~agents[a]->docking.traits) != 0) continue;
                Scene pair;
                pair.contacts = scene.contacts;
                pair.sockets = {*sockets[s]};
                pair.sockets[0].state = SocketState::Open;
                pair.sockets[0].required = true;
                pair.agents = {*agents[a]};
                pair.agents[0].docking = {};
                pair.agents[0].docking.seeking = true;
                pair.agents[0].docking.traits = ~std::uint64_t{0};
                pair.memory = scene.memory;
                const Answer alone = ask(pair);
                if (alone.matches[0].socket == no_id) continue;
                double extra = 0;
                for (const PairCost& cost : scene.pairs) {
                    if (cost.agent == agents[a]->id && cost.socket == sockets[s]->id) {
                        extra = std::max(extra, cost.seconds);
                    }
                }
                if (extra == infinity) continue;
                ms[s][a] = std::llround(alone.matches[0].arrival_alone * 1000) +
                           std::llround(extra * 1000);
                if (sockets[s]->state != SocketState::Open && fixed[s] < 0 && keeper[s] < 0 &&
                    committed[a] == static_cast<int>(s)) {
                    keeper[s] = static_cast<int>(a);
                }
            }
        }
    }

    bool allowed(std::size_t s, std::size_t a) const {
        if (fixed[s] >= 0 || ms[s][a] < 0) return false;
        if (sockets[s]->state != SocketState::Open) return keeper[s] == static_cast<int>(a);
        for (std::size_t k = 0; k < sockets.size(); ++k) {
            if (keeper[k] == static_cast<int>(a) && !sockets[s]->required) return false;
        }
        return true;
    }

    Cost cost_of(const std::vector<int>& list) const {
        int empty = 0;
        int taken = 0;
        std::int64_t sum = 0;
        for (std::size_t s = 0; s < sockets.size(); ++s) {
            if (fixed[s] >= 0) continue;
            const bool open = sockets[s]->state == SocketState::Open;
            if (list[s] >= 0) {
                sum += ms[s][static_cast<std::size_t>(list[s])];
            } else if (open && sockets[s]->required) {
                ++empty;
            } else if (open) {
                sum += std::llround(scene.policy.empty_price * 1000);
            } else if (keeper[s] >= 0) {
                ++taken;
            }
        }
        for (std::size_t a = 0; a < agents.size(); ++a) {
            if (out_of_it(a) || committed[a] < 0) continue;
            if (list[static_cast<std::size_t>(committed[a])] != static_cast<int>(a)) {
                sum += std::llround(scene.policy.keep_price * 1000);
            }
        }
        return {empty, taken, sum};
    }

    void search(std::size_t s, unsigned used, std::vector<int>& list, Cost& best,
                std::vector<int>& best_list, int& ties) const {
        if (s == sockets.size()) {
            const Cost cost = cost_of(list);
            if (best_list.empty() || cost < best) {
                best = cost;
                best_list = list;
                ties = 1;
            } else if (cost == best) {
                ++ties;
            }
            return;
        }
        for (std::size_t a = 0; a < agents.size(); ++a) {
            if ((used >> a & 1U) != 0 || !allowed(s, a)) continue;
            list[s] = static_cast<int>(a);
            search(s + 1, used | 1U << a, list, best, best_list, ties);
        }
        list[s] = -1;
        search(s + 1, used, list, best, best_list, ties);
    }
};

struct Tally {
    int ties = 0, infeasible = 0, taken = 0, kept_shut = 0, empty_optional = 0, moved = 0;
    std::array<int, 12> reasons{};
    std::array<int, 8> seats{};
};

void compare(const Scene& scene, Tally& tally) {
    const Answer answer = ask(scene);
    check_consistent(scene, answer);
    const Solver solver(scene);
    std::vector<int> list(solver.sockets.size(), -1);
    std::vector<int> best_list;
    Cost best;
    int ties = 0;
    solver.search(0, 0, list, best, best_list, ties);
    tally.ties += ties > 1 ? 1 : 0;
    tally.infeasible += answer.result.feasible ? 0 : 1;
    tally.taken += std::get<1>(best) > 0 ? 1 : 0;

    REQUIRE(answer.matches.size() == solver.agents.size());
    std::vector<int> socket_of(solver.agents.size(), -1);
    for (std::size_t s = 0; s < solver.sockets.size(); ++s) {
        const Socket& socket = *solver.sockets[s];
        const Seat& seat = answer.seats[s];
        const int a = solver.fixed[s] >= 0 ? solver.fixed[s] : best_list[s];
        if (a >= 0) socket_of[static_cast<std::size_t>(a)] = static_cast<int>(s);
        const Id expected = a >= 0 ? solver.agents[static_cast<std::size_t>(a)]->id : no_id;
        INFO("socket " << socket.id << " has " << seat.agent << ", should have " << expected);
        REQUIRE(seat.agent == expected);
        // Its reason.
        bool anybody = false;
        for (std::size_t k = 0; k < solver.agents.size(); ++k) anybody |= solver.allowed(s, k);
        const bool owned = std::any_of(scene.contacts.begin(), scene.contacts.end(),
                                       [&](const Contact& c) { return c.id == socket.owner; });
        const bool locked =
                a >= 0 && solver.settled[static_cast<std::size_t>(a)] == MatchReason::Locked;
        const SeatReason reason = locked                                  ? SeatReason::Locked
                                  : !owned                                ? SeatReason::OwnerMissing
                                  : socket.state == SocketState::Occupied ? SeatReason::Occupied
                                  : socket.state == SocketState::Closed   ? SeatReason::Closed
                                  : a >= 0                                ? SeatReason::Matched
                                  : !anybody       ? SeatReason::NoEligibleAgent
                                  : socket.required ? SeatReason::TooFewAgents
                                                    : SeatReason::LeftEmpty;
        REQUIRE(seat.reason == reason);
        REQUIRE(seat.missing == (socket.required && reason != SeatReason::Locked &&
                                 reason != SeatReason::Matched));
        ++tally.seats[static_cast<std::size_t>(reason)];
        if (reason == SeatReason::LeftEmpty) ++tally.empty_optional;
        if (solver.keeper[s] >= 0 && a >= 0) ++tally.kept_shut;
    }
    for (std::size_t a = 0; a < solver.agents.size(); ++a) {
        const Match& match = answer.matches[a];
        const int s = socket_of[a];
        MatchReason reason = solver.settled[a];
        if (reason == MatchReason::New) {
            if (s >= 0) {
                reason = solver.committed[a] == s   ? MatchReason::Kept
                         : solver.committed[a] >= 0 ? MatchReason::Moved
                                                    : MatchReason::New;
            } else {
                bool any = false;
                bool free = false;
                for (std::size_t k = 0; k < solver.sockets.size(); ++k) {
                    if (!solver.allowed(k, a)) continue;
                    any = true;
                    free |= answer.seats[k].reason == SeatReason::LeftEmpty;
                }
                reason = !any   ? MatchReason::NotEligible
                         : free ? MatchReason::NotWorthIt
                                : MatchReason::NoSocketLeft;
            }
        }
        INFO("agent " << match.agent << " is " << describe(match.reason) << ", should be "
                      << describe(reason));
        REQUIRE(match.reason == reason);
        ++tally.reasons[static_cast<std::size_t>(reason)];
        if (reason != MatchReason::Locked && reason != MatchReason::Pinned &&
            reason != MatchReason::InCorridor) {
            REQUIRE((match.socket != no_id) == (match.arrival_alone < infinity));
        }
    }
}

Scene random_scene(std::mt19937_64& random) {
    const auto pick = [&](std::uint64_t n) { return random() % n; };
    Scene scene;
    const std::size_t sockets = 1 + pick(4);
    const std::size_t agents = pick(6);
    // Vessels in a row, drones on a grid: many pairs of the same length, so many ties.
    std::vector<Id> ids;
    for (Id id = 1; id <= 12; ++id) ids.push_back(id);
    std::shuffle(ids.begin(), ids.end(), random);
    for (std::size_t s = 0; s < sockets; ++s) {
        const Id owner = 50 + ids[s];
        Contact contact = vessel(owner, {0, 40.0 * static_cast<double>(pick(3)), 0});
        if (pick(12) != 0) scene.contacts.push_back(contact);
        Socket socket = seat_at(ids[s], owner);
        socket.required = pick(2) == 0;
        socket.needs = pick(4) == 0 ? 1 : 0;
        const std::uint64_t state = pick(8);
        socket.state = state == 0   ? SocketState::Occupied
                       : state == 1 ? SocketState::Closed
                                    : SocketState::Open;
        scene.sockets.push_back(socket);
    }
    std::shuffle(ids.begin(), ids.end(), random);
    std::set<Id> locked;
    const auto some_socket = [&]() -> Id {
        return pick(10) == 0 ? 99 : scene.sockets[pick(sockets)].id;
    };
    for (std::size_t a = 0; a < agents; ++a) {
        Agent agent = drone(20 + ids[a], {60.0 + 20.0 * static_cast<double>(pick(3)),
                                          40.0 * static_cast<double>(pick(3)), 0});
        agent.docking.traits = pick(3) == 0 ? 0 : 1;
        agent.docking.seeking = pick(6) != 0;
        agent.docking.pinned = pick(8) == 0;
        if (pick(3) == 0) agent.docking.command = DockingCommand::Approach;
        if (pick(12) == 0) agent.docking.command = DockingCommand::Withdraw;
        if (agent.docking.pinned || agent.docking.command != DockingCommand::None) {
            agent.docking.socket = some_socket();
        }
        if (pick(20) == 0) agent.ability.turn_rate = 0;
        if (pick(20) == 0) agent.ability.authority = 0;
        if (pick(20) == 0) agent.state = FlightState::Uncontrolled;
        if (pick(10) == 0) {
            agent.state = FlightState::Excluded;
            agent.docking.socket = pick(4) == 0 ? no_id : some_socket();
            if (agent.docking.socket != no_id && !locked.insert(agent.docking.socket).second) {
                agent.docking.socket = no_id;
            }
        }
        scene.agents.push_back(agent);
        if (pick(4) == 0 && agent.docking.socket != no_id) {
            // One draw after the other: compilers evaluate arguments in different orders.
            const Id in = pick(6) == 0 ? some_socket() : agent.docking.socket;
            const DockStage stage = pick(3) == 0   ? DockStage::Leaving
                                    : pick(5) == 0 ? DockStage::Staged
                                                   : DockStage::Inside;
            scene.put_in_corridor(agent.id, in, stage);
        }
    }
    const std::uint64_t extra = pick(4);
    for (std::uint64_t k = 0; k < extra && agents > 0; ++k) {
        PairCost cost;
        cost.agent = pick(8) == 0 ? 77 : scene.agents[pick(agents)].id;
        cost.socket = some_socket();
        cost.seconds = pick(3) == 0 ? infinity : static_cast<double>(pick(4)) * 5.0;
        scene.pairs.push_back(cost);
    }
    scene.policy.keep_price = std::array<double, 3>{0, 5, 40}[pick(3)];
    scene.policy.empty_price = std::array<double, 4>{0, 35, 50, 600}[pick(4)];
    return scene;
}

}  // namespace

TEST_CASE("assign: equal to exhaustive search over the rules of assign.h", "[assign]") {
    std::mt19937_64 random(20261230);
    Tally tally;
    for (int k = 0; k < 20000; ++k) {
        INFO("scene " << k);
        compare(random_scene(random), tally);
    }
    INFO("ties " << tally.ties << ", infeasible " << tally.infeasible << ", taken from a shut seat "
                 << tally.taken << ", kept at one " << tally.kept_shut << ", optional left empty "
                 << tally.empty_optional);
    CHECK(tally.ties > 500);
    CHECK(tally.infeasible > 500);
    CHECK(tally.taken > 50);
    CHECK(tally.kept_shut > 50);
    CHECK(tally.empty_optional > 200);
    for (std::size_t k = 0; k < tally.reasons.size(); ++k) {
        INFO(describe(static_cast<MatchReason>(k)) << ": " << tally.reasons[k]);
        CHECK(tally.reasons[k] > 50);
    }
    for (std::size_t k = 0; k < tally.seats.size(); ++k) {
        INFO(describe(static_cast<SeatReason>(k)) << ": " << tally.seats[k]);
        CHECK(tally.seats[k] > 50);
    }
}

TEST_CASE("assign: the order of the input never matters", "[assign]") {
    std::mt19937_64 random(8);
    for (int k = 0; k < 1500; ++k) {
        Scene scene = random_scene(random);
        const Answer first = ask(scene, 0x00);
        std::shuffle(scene.agents.begin(), scene.agents.end(), random);
        std::shuffle(scene.sockets.begin(), scene.sockets.end(), random);
        std::shuffle(scene.contacts.begin(), scene.contacts.end(), random);
        std::shuffle(scene.pairs.begin(), scene.pairs.end(), random);
        const Answer second = ask(scene, 0xff);
        REQUIRE(first.matches == second.matches);
        REQUIRE(first.seats == second.seats);
        REQUIRE(first.result.status == second.result.status);
    }
}

TEST_CASE("assign: exact ties go to the lowest ids by socket", "[assign]") {
    // Four drones in one place, four seats in one place: every match costs the same.
    Scene scene;
    for (Id k = 1; k <= 4; ++k) {
        scene.contacts.push_back(vessel(200 + k, {0, 0, 0}));
        scene.sockets.push_back(seat_at(105 - k, 200 + k));
        scene.agents.push_back(drone(10 * (5 - k), {70, 0, 0}));
    }
    const Answer all = ask(scene);
    for (Id k = 1; k <= 4; ++k) CHECK(all.seat(100 + k).agent == 10 * k);
    // Two seats for four: the two lowest.
    scene.sockets.resize(2);  // 104 and 103
    const Answer two = ask(scene);
    CHECK(two.seat(103).agent == 10);
    CHECK(two.seat(104).agent == 20);
    CHECK(two.match(30).reason == MatchReason::NoSocketLeft);
    // Four seats for two drones, all optional: the lowest seats, an empty one counts as largest.
    Scene few = scene;
    few.sockets.clear();
    for (Id k = 1; k <= 4; ++k) few.sockets.push_back(seat_at(100 + k, 200 + k));
    few.agents.resize(2);  // 40 and 30
    const Answer lowest = ask(few);
    CHECK(lowest.seat(101).agent == 30);
    CHECK(lowest.seat(102).agent == 40);
    CHECK(lowest.seat(103).reason == SeatReason::LeftEmpty);
}

TEST_CASE("assign: who takes part", "[assign]") {
    Scene scene = two_and_two();
    scene.agents.push_back(drone(3, {90, 0, 0}));
    scene.agent(3).docking.seeking = false;
    CHECK_FALSE(ask(scene).has(3));
    scene.agent(3).docking.command = DockingCommand::Withdraw;
    scene.agent(3).docking.socket = 101;
    scene.put_in_corridor(3, 101, DockStage::Leaving);
    CHECK_FALSE(ask(scene).has(3));  // cancelled: it is not sent anywhere
    scene.agent(3).docking.command = DockingCommand::Approach;
    CHECK(ask(scene).match(3).reason == MatchReason::InCorridor);
    scene.agent(3).docking.command = DockingCommand::None;
    scene.agent(3).docking.pinned = true;
    CHECK(ask(scene).match(3).reason == MatchReason::Pinned);
    scene.agent(3).docking.pinned = false;
    scene.lock(3, 101);
    CHECK(ask(scene).match(3).reason == MatchReason::Locked);
    scene.agent(3).docking.socket = no_id;
    CHECK_FALSE(ask(scene).has(3));
    scene.agent(3).docking.seeking = true;
    CHECK(ask(scene).match(3).reason == MatchReason::NotAvailable);
    scene.agent(3).state = FlightState::Active;
    CHECK(ask(scene).match(3).reason == MatchReason::NoSocketLeft);
    scene.agent(3).ability.authority = 0;
    CHECK(ask(scene).match(3).reason == MatchReason::NotAvailable);
    scene.agent(3).ability.authority = 1;
    scene.agent(3).feedback.status = PilotStatus::NoControl;
    CHECK(ask(scene).match(3).reason == MatchReason::NotAvailable);
    // Nobody at all, and nothing at all.
    scene.agents.clear();
    CHECK(ask(scene).result.status == AssignStatus::Feasible);
    scene.sockets[0].required = true;
    const Answer nobody = ask(scene);
    CHECK(nobody.result.status == AssignStatus::Infeasible);
    CHECK(nobody.seats[0].reason == SeatReason::NoEligibleAgent);
    CHECK(ask(Scene{}).result.feasible);
}

TEST_CASE("assign: the keep price is what a broken pair must save", "[assign]") {
    // 1 and 2 are committed the wrong way round. A newcomer, or a trade of two, wins only beyond
    // the price: tested just below and just above what it saves.
    Scene scene = two_and_two();
    const Answer free = ask(scene);
    REQUIRE(free.socket_of(1) == 101);
    const double near = free.match(1).arrival_alone;
    scene.commit(1, 102);
    scene.agents.erase(scene.agents.begin() + 1);
    scene.sockets[0].required = scene.sockets[1].required = false;
    scene.policy.empty_price = 1000;
    scene.policy.keep_price = 1e5;
    const double far = ask(scene).match(1).arrival_alone;
    REQUIRE(far > near + 50);
    // Alone, between two seats: breaking one pair saves far - near.
    scene.policy.keep_price = far - near + 0.01;
    CHECK(ask(scene).match(1).reason == MatchReason::Kept);
    scene.policy.keep_price = far - near - 0.01;
    CHECK(ask(scene).match(1).reason == MatchReason::Moved);
    CHECK(ask(scene).socket_of(1) == 101);
    // Two that trade break two pairs, and save twice as much here.
    scene = two_and_two();
    scene.commit(1, 102);
    scene.commit(2, 101);
    scene.policy.keep_price = far - near + 0.01;
    CHECK(ask(scene).match(1).reason == MatchReason::Kept);
    CHECK(ask(scene).match(2).reason == MatchReason::Kept);
    scene.policy.keep_price = far - near - 0.01;
    CHECK(ask(scene).match(1).reason == MatchReason::Moved);
    CHECK(ask(scene).match(2).reason == MatchReason::Moved);
    // A newcomer that is sooner there takes the seat only if he is that much sooner.
    scene = two_and_two();
    scene.sockets.resize(1);
    scene.agents = {drone(1, {110, 0, 0}), drone(2, {60, 0, 0})};
    const double late = ask(scene).match(2).arrival_alone;
    REQUIRE(ask(scene).socket_of(2) == 101);
    scene.commit(1, 101);
    scene.policy.keep_price = 1e4;
    const double gain = ask(scene).match(1).arrival_alone - late;
    REQUIRE(gain > 5);
    scene.policy.keep_price = gain + 0.01;
    CHECK(ask(scene).socket_of(1) == 101);
    scene.policy.keep_price = gain - 0.01;
    CHECK(ask(scene).socket_of(2) == 101);
    CHECK(ask(scene).match(1).reason == MatchReason::NoSocketLeft);
}

TEST_CASE("assign: an optional seat is filled if it is worth it, a required one always",
          "[assign]") {
    Scene scene = two_and_two();
    scene.agents.resize(1);
    scene.sockets.resize(1);
    const double seconds = ask(scene).match(1).arrival_alone;
    scene.policy.empty_price = seconds + 0.01;
    CHECK(ask(scene).socket_of(1) == 101);
    scene.policy.empty_price = seconds - 0.01;
    const Answer idle = ask(scene);
    CHECK(idle.match(1).reason == MatchReason::NotWorthIt);
    CHECK(idle.match(1).arrival_alone == infinity);
    CHECK(idle.seat(101).reason == SeatReason::LeftEmpty);
    CHECK_FALSE(idle.seat(101).missing);
    CHECK(idle.result.feasible);
    scene.sockets[0].required = true;
    scene.pairs = {{1, 101, 1e5}};
    CHECK(ask(scene).socket_of(1) == 101);
    // One agent, an optional seat next to it, a required one far away.
    scene = two_and_two();
    scene.agents.resize(1);
    scene.socket(102).required = true;
    CHECK(ask(scene).socket_of(1) == 102);
}

TEST_CASE("assign: needs, traits and pair costs", "[assign]") {
    Scene scene = two_and_two();
    scene.socket(101).needs = 0b101;
    scene.agent(1).docking.traits = 0b001;
    scene.agent(2).docking.traits = 0b111;
    Answer answer = ask(scene);
    CHECK(answer.socket_of(1) == 102);
    CHECK(answer.socket_of(2) == 101);
    // Never this pair.
    scene = two_and_two();
    scene.pairs = {{1, 101, infinity}, {1, 102, infinity}, {1, 102, 1}};
    answer = ask(scene);
    CHECK(answer.match(1).reason == MatchReason::NotEligible);
    CHECK(answer.socket_of(2) == 102);
    // Seconds on top of the estimate, the largest entry, none for ids that are not there.
    scene.pairs = {{1, 101, 3}, {1, 101, 300}, {1, 101, 7}, {2, 102, 300}, {8, 101, 5},
                   {1, 800, infinity}};
    answer = ask(scene);
    CHECK(answer.socket_of(1) == 102);
    CHECK(answer.socket_of(2) == 101);
    // No turn ability: step() would not take it.
    scene.pairs.clear();
    scene.agent(1).ability.turn_acceleration = 0;
    CHECK(ask(scene).match(1).reason == MatchReason::NotEligible);
}

TEST_CASE("assign: the best claim to a seat", "[assign]") {
    // Design record, section 12, scene 7. Whoever loses it may have another seat.
    Scene scene = two_and_two();
    scene.agents.push_back(drone(3, {70, 0, 0}));
    scene.agent(2).position = {80, 0, 0};
    SECTION("pinned against in the corridor") {
        scene.agent(1).docking.pinned = true;
        scene.agent(1).docking.socket = 101;
        scene.commit(2, 101);
        scene.put_in_corridor(2, 101);
        const Answer answer = ask(scene);
        CHECK(answer.match(2).reason == MatchReason::InCorridor);
        CHECK(answer.socket_of(2) == 101);
        CHECK(answer.match(1).reason == MatchReason::PinUnusable);
        CHECK(answer.socket_of(1) == 102);
        CHECK(answer.match(1).arrival_alone < infinity);
    }
    SECTION("in the corridor against locked") {
        scene.commit(1, 101);
        scene.put_in_corridor(1, 101);
        scene.lock(2, 101);
        const Answer answer = ask(scene);
        CHECK(answer.match(2).reason == MatchReason::Locked);
        CHECK(answer.match(2).arrival_alone == 0);
        CHECK(answer.match(1).reason == MatchReason::SeatLost);
        CHECK(answer.socket_of(1) == 102);
        CHECK(answer.seat(101).reason == SeatReason::Locked);
    }
    SECTION("two in one corridor, and the one Leaving counts") {
        scene.commit(1, 101);
        scene.commit(2, 101);
        scene.put_in_corridor(2, 101);
        scene.put_in_corridor(1, 101, DockStage::Leaving);
        const Answer answer = ask(scene);
        CHECK(answer.match(1).reason == MatchReason::InCorridor);
        CHECK(answer.socket_of(1) == 101);
        CHECK(answer.match(2).reason == MatchReason::SeatLost);
    }
    SECTION("two pinned") {
        for (const Id id : {Id{2}, Id{3}}) {
            scene.agent(id).docking.pinned = true;
            scene.agent(id).docking.socket = 101;
        }
        const Answer answer = ask(scene);
        CHECK(answer.match(2).reason == MatchReason::Pinned);
        CHECK(answer.match(3).reason == MatchReason::PinUnusable);
    }
    SECTION("a pinned pair is kept whatever it costs and whatever the traits") {
        scene.socket(102).needs = 4;
        scene.agent(1).docking.pinned = true;
        scene.agent(1).docking.socket = 102;
        scene.pairs = {{1, 102, infinity}};
        scene.agent(1).ability.turn_rate = 0;
        const Answer answer = ask(scene);
        CHECK(answer.match(1).reason == MatchReason::Pinned);
        CHECK(answer.match(1).arrival_alone == infinity);
        CHECK(answer.seat(102).reason == SeatReason::Matched);
    }
    SECTION("a pin to a socket that is not there") {
        scene.agent(1).docking.pinned = true;
        scene.agent(1).docking.socket = 555;
        CHECK(ask(scene).match(1).reason == MatchReason::PinUnusable);
        CHECK(ask(scene).socket_of(1) == 101);
    }
    SECTION("locked in a socket that is not there") {
        scene.lock(1, 555);
        const Answer answer = ask(scene);
        CHECK(answer.match(1).reason == MatchReason::Locked);
        CHECK(answer.socket_of(1) == 555);
        CHECK(answer.match(1).arrival_alone == 0);
    }
    SECTION("staged is not in the corridor") {
        scene.commit(3, 101);
        scene.put_in_corridor(3, 101, DockStage::Staged);
        scene.policy.keep_price = 0;
        CHECK(ask(scene).socket_of(1) == 101);
        CHECK(ask(scene).match(3).reason == MatchReason::Moved);
    }
}

TEST_CASE("assign: a seat that is shut keeps its agent and gets no other", "[assign]") {
    // Design record, section 12, scene 6.
    for (const SocketState shut : {SocketState::Occupied, SocketState::Closed}) {
        Scene scene = two_and_two();
        scene.agents = {drone(1, {60, 0, 0})};
        scene.socket(102).state = shut;
        scene.socket(102).required = true;
        CHECK(ask(scene).socket_of(1) == 101);  // offered to nobody new
        CHECK(ask(scene).seat(102).agent == no_id);
        scene.commit(1, 102);
        // 101 is optional and much nearer, and nothing would be charged for moving.
        scene.policy.keep_price = 0;
        const Answer stays = ask(scene);
        CHECK(stays.match(1).reason == MatchReason::Kept);
        CHECK(stays.socket_of(1) == 102);
        CHECK(stays.seat(102).agent == 1);
        CHECK(stays.seat(102).reason ==
              (shut == SocketState::Occupied ? SeatReason::Occupied : SeatReason::Closed));
        CHECK(stays.seat(102).missing);
        CHECK_FALSE(stays.result.feasible);
        // Required, and nobody else: it goes, whatever the keep price.
        scene.socket(101).required = true;
        scene.policy.keep_price = 1e5;
        const Answer goes = ask(scene);
        CHECK(goes.match(1).reason == MatchReason::Moved);
        CHECK(goes.socket_of(1) == 101);
        CHECK(goes.seat(102).agent == no_id);
        // Somebody else is there for it, however far.
        scene.agents.push_back(drone(2, {3000, 0, 0}));
        const Answer other = ask(scene);
        CHECK(other.match(1).reason == MatchReason::Kept);
        CHECK(other.socket_of(2) == 101);
        // Open again: feasible, without a new command.
        scene.socket(102).state = SocketState::Open;
        CHECK(ask(scene).result.feasible);
        CHECK(ask(scene).match(1).reason == MatchReason::Kept);
    }
    // Two committed to it: the lowest id, unless that one may not have it.
    Scene scene = two_and_two();
    scene.agents.push_back(drone(3, {90, 0, 0}));
    scene.socket(102).state = SocketState::Closed;
    scene.socket(102).needs = 1;
    scene.commit(1, 102);
    scene.commit(3, 102);
    scene.agent(3).docking.traits = 1;
    CHECK(ask(scene).seat(102).agent == 3);
    CHECK(ask(scene).match(1).reason == MatchReason::Moved);
    scene.agent(1).docking.traits = 1;
    CHECK(ask(scene).seat(102).agent == 1);
    CHECK(ask(scene).match(3).reason == MatchReason::Moved);
}

TEST_CASE("assign: an owner that is not there", "[assign]") {
    Scene scene = two_and_two();
    scene.contacts.resize(1);
    scene.socket(102).required = true;
    scene.commit(2, 102);
    const Answer answer = ask(scene);
    CHECK(answer.seat(102).reason == SeatReason::OwnerMissing);
    CHECK(answer.seat(102).missing);
    CHECK_FALSE(answer.result.feasible);
    CHECK(answer.socket_of(2) == no_id);
    // Locked in it all the same: then the seat is filled.
    scene.lock(2, 102);
    CHECK(ask(scene).seat(102).reason == SeatReason::Locked);
    CHECK(ask(scene).result.feasible);
}

TEST_CASE("assign: a least cause names the seats and the agents that fall short", "[assign]") {
    // Three required seats need trait 1, two drones have it; a fourth seat takes anybody.
    Scene scene;
    for (Id k = 1; k <= 4; ++k) {
        scene.contacts.push_back(vessel(200 + k, {0, 60.0 * static_cast<double>(k), 0}));
        scene.sockets.push_back(seat_at(100 + k, 200 + k));
        scene.sockets.back().required = true;
        scene.sockets.back().needs = k == 2 ? 0 : 1;
        scene.agents.push_back(drone(k, {70, 60.0 * static_cast<double>(k), 0}));
        scene.agents.back().docking.traits = k >= 3 ? 1 : 0;
    }
    const Answer answer = ask(scene);
    CHECK(answer.result.status == AssignStatus::Infeasible);
    CHECK(answer.result.required == 4);
    CHECK(answer.result.required_missing == 1);
    CHECK(answer.result.matched == 3);
    for (Id k = 1; k <= 4; ++k) {
        CHECK(answer.seat(100 + k).in_cause == (k != 2));
        CHECK(answer.match(k).in_cause == (k >= 3));
    }
    std::uint32_t missing = 0;
    for (const Seat& seat : answer.seats) {
        if (seat.missing) {
            ++missing;
            CHECK(seat.reason == SeatReason::TooFewAgents);
        }
    }
    CHECK(missing == 1);
    // With a third one everything is well, and nothing is marked.
    scene.agent(1).docking.traits = 1;
    const Answer well = ask(scene);
    CHECK(well.result.feasible);
    for (const Seat& seat : well.seats) CHECK_FALSE(seat.in_cause);
}

TEST_CASE("assign: the size of the owner does not depend on which seat is filled", "[assign]") {
    // Two seats at one ball, the deep one reaching farther out than its proxy. Whether the other
    // seat has somebody locked in it or not, the estimate for this one is the same, as its staging
    // point is (dock.h).
    Scene scene;
    scene.contacts = {vessel(201, {0, 0, 0})};
    scene.sockets = {seat_at(101, 201), seat_at(102, 201)};
    scene.sockets[1].position = {0, 14, 0};
    scene.sockets[1].axis = {0, 1, 0};
    const double half = std::sqrt(0.5);
    scene.sockets[1].orientation = {half, half, 0, 0};  // +z to -y
    scene.agents = {drone(1, {60, 0, 0}), drone(2, {0, 60, 0})};
    const double empty = ask(scene).match(1).arrival_alone;
    REQUIRE(ask(scene).socket_of(1) == 101);
    scene.lock(2, 102);
    CHECK(ask(scene).match(1).arrival_alone == empty);
    // Without that seat the owner is smaller and the staging point nearer to it.
    scene.agents.resize(1);
    scene.sockets.resize(1);
    CHECK(ask(scene).match(1).arrival_alone != empty);
}

TEST_CASE("assign: the published sizes are enough and nothing is written past them", "[assign]") {
    static_assert(assign_bytes(256, 256) == 315392);
    std::mt19937_64 random(12);
    for (int k = 0; k < 3000; ++k) {
        const Scene scene = random_scene(random);
        const Answer reference = ask(scene);
        MatchPolicy policy = scene.policy;
        policy.pairs = scene.pairs;
        const std::size_t bytes = reference.result.required_scratch_bytes;
        REQUIRE(bytes == assign_bytes(reference.result.required_matches,
                                      reference.result.required_seats));
        // Exactly that many, at any address, with a fence round everything.
        const std::size_t off = 16 + static_cast<std::size_t>(k) % 8;
        std::vector<std::byte> scratch(bytes + 64, std::byte{0x5a});
        std::vector<Match> matches(reference.matches.size() + 1);
        std::vector<Seat> seats(reference.seats.size() + 1);
        matches.back().agent = seats.back().agent = 4711;
        const AssignResult got = assign(scene.snapshot(), scene.config, *scene.memory, policy,
                                        std::span(scratch).subspan(off, bytes),
                                        std::span(matches).first(reference.matches.size()),
                                        std::span(seats).first(reference.seats.size()));
        REQUIRE(got.status == reference.result.status);
        for (std::size_t j = 0; j < scratch.size(); ++j) {
            if (j < off || j >= off + bytes) REQUIRE((scratch[j] == std::byte{0x5a}));
        }
        REQUIRE(matches.back().agent == 4711);
        REQUIRE(seats.back().agent == 4711);
        matches.pop_back();
        seats.pop_back();
        REQUIRE(matches == reference.matches);
        REQUIRE(seats == reference.seats);
    }
}

TEST_CASE("assign: what is too small is named and nothing is written", "[assign]") {
    const Scene scene = two_and_two();
    const Snapshot world = scene.snapshot();
    std::vector<std::byte> scratch(assign_bytes(2, 2));
    std::array<Match, 2> matches{};
    std::array<Seat, 2> seats{};
    matches[0].agent = seats[0].socket = 4711;
    const auto untouched = [&] { return matches[0].agent == 4711 && seats[0].socket == 4711; };
    const auto run = [&](std::size_t bytes, std::size_t m, std::size_t s) {
        return assign(world, {}, *scene.memory, {}, std::span(scratch).first(bytes),
                      std::span(matches).first(m), std::span(seats).first(s));
    };
    for (const std::size_t bytes : {scratch.size() - 1, std::size_t{7}, std::size_t{0}}) {
        const AssignResult small = run(bytes, 2, 2);
        CHECK(small.status == AssignStatus::CapacityExceeded);
        CHECK(small.problem == Problem::WorkspaceTooSmall);
        CHECK(small.offending_kind == Entity::Workspace);
        CHECK_FALSE(small.feasible);
        CHECK(small.required_scratch_bytes == assign_bytes(2, 2));
        CHECK(small.required_matches == 2);
        CHECK(small.required_seats == 2);
        CHECK(small.match_count == 0);
        CHECK(small.seat_count == 0);
        CHECK(untouched());
    }
    CHECK(run(scratch.size(), 1, 2).problem == Problem::OutputTooSmall);
    CHECK(run(scratch.size(), 2, 1).status == AssignStatus::CapacityExceeded);
    CHECK(untouched());
    CHECK(run(scratch.size(), 2, 2).status == AssignStatus::Feasible);
    CHECK_FALSE(untouched());

    Scene crowd;
    for (Id id = 1; id <= max_agents + 1; ++id) {
        crowd.agents.push_back(drone(id, {20.0 * static_cast<double>(id), 0, 0}));
    }
    const Answer many = ask(crowd);
    CHECK(many.result.status == AssignStatus::CapacityExceeded);
    CHECK(many.result.problem == Problem::TooManyAgents);
}

TEST_CASE("assign: invalid input is refused with its first problem", "[assign]") {
    Scene scene = two_and_two();
    const auto refused = [&](Problem problem, Entity kind, Id id) {
        const Answer answer = ask(scene);
        INFO(describe(answer.result.problem) << ", id " << answer.result.offending_id);
        CHECK(answer.result.status == AssignStatus::InvalidInput);
        CHECK(answer.result.problem == problem);
        CHECK(answer.result.offending_kind == kind);
        CHECK(answer.result.offending_id == id);
        CHECK(answer.result.match_count == 0);
        CHECK(answer.result.required_seats == scene.sockets.size());
    };
    const double nan = std::nan("");
    SECTION("policy") {
        for (const double bad : {-1.0, 1e5 + 1}) {
            scene.policy = {};
            scene.policy.keep_price = bad;
            refused(Problem::ConfigOutOfRange, Entity::Config, no_id);
            scene.policy = {};
            scene.policy.empty_price = bad;
            refused(Problem::ConfigOutOfRange, Entity::Config, no_id);
        }
        scene.policy = {};
        scene.policy.cruise_speed = 0;
        refused(Problem::ConfigOutOfRange, Entity::Config, no_id);
        scene.policy.cruise_speed = nan;
        refused(Problem::NotFinite, Entity::Config, no_id);
        scene.policy.cruise_speed = infinity;
        CHECK(ask(scene).result.feasible);
        scene.pairs = {{1, 101, -1}};
        refused(Problem::ConfigOutOfRange, Entity::Config, no_id);
        scene.pairs = {{1, 101, nan}};
        refused(Problem::NotFinite, Entity::Config, no_id);
    }
    SECTION("memory of another version") {
        scene.memory->version = 1;
        refused(Problem::MemoryVersionMismatch, Entity::Memory, no_id);
    }
    SECTION("ids") {
        scene.agents[1].id = 1;
        refused(Problem::DuplicateId, Entity::Agent, 1);
    }
    SECTION("socket ids") {
        scene.sockets[1].id = 101;
        refused(Problem::DuplicateId, Entity::Socket, 101);
    }
    SECTION("two locked in one") {
        scene.lock(1, 102);
        scene.lock(2, 102);
        refused(Problem::SocketLockedTwice, Entity::Socket, 102);
    }
    SECTION("a socket out of range") {
        scene.sockets[0].axis = {1, 1, 0};
        scene.sockets[1].axis = {1, 1, 0};
        std::swap(scene.sockets[0], scene.sockets[1]);
        refused(Problem::SocketOutOfRange, Entity::Socket, 101);
    }
    SECTION("an agent that is nowhere") {
        scene.agents[1].position.x = nan;
        refused(Problem::NotFinite, Entity::Agent, 2);
    }
}

TEST_CASE("assign: extreme prices and distances stay exact", "[assign]") {
    Scene scene = two_and_two();
    scene.policy.keep_price = 1e5;
    scene.policy.empty_price = 1e5;
    scene.sockets[0].required = scene.sockets[1].required = true;
    // Cut off at the largest cost there is: both ways are equal, and the ids decide.
    scene.pairs = {{1, 101, 1e300}, {1, 102, 1e300}, {2, 101, 1e300}, {2, 102, 1e300}};
    Answer answer = ask(scene);
    CHECK(answer.result.feasible);
    CHECK(answer.socket_of(1) == 101);
    // Even then a committed pair is not broken for nothing.
    scene.commit(1, 102);
    scene.commit(2, 101);
    answer = ask(scene);
    CHECK(answer.match(1).reason == MatchReason::Kept);
    CHECK(answer.match(2).reason == MatchReason::Kept);
}

TEST_CASE("assign: B02 step by step", "[assign][b02]") {
    // The cassette: four required seats that need trait 1, drones 11 to 16, 16 without it, 12
    // pinned to seat 2, seat 3 taken by something else.
    Scene scene;
    Contact cassette = vessel(9, {0, 0, 0}, 15);
    cassette.velocity = {3, 0, 0};
    cassette.angular_velocity = {0, 0, 0.02};
    scene.contacts = {cassette};
    for (Id k = 1; k <= 4; ++k) {
        Socket socket = seat_at(k, 9);
        socket.position = {k <= 2 ? -5.0 : 5.0, k % 2 == 0 ? -5.55 : 5.55, -5.65};
        socket.axis = {0, 0, -1};
        socket.orientation = {1, 0, 0, 0};
        socket.required = true;
        socket.needs = 1;
        scene.sockets.push_back(socket);
    }
    const std::array<Vec3, 6> starts{Vec3{-50, 20, -30}, {40, -40, -20}, {50, 30, -40},
                                     {-30, -50, -50},    {20, 60, -10},  {10, 10, -45}};
    for (std::size_t k = 0; k < starts.size(); ++k) {
        scene.agents.push_back(drone(11 + static_cast<Id>(k), starts[k]));
        scene.agents.back().velocity = {3, 0, 0};
        scene.agents.back().docking.traits = k == 5 ? 0 : 1;
    }
    scene.agent(12).docking.pinned = true;
    scene.agent(12).docking.socket = 2;
    scene.socket(3).state = SocketState::Occupied;

    // 1. Three of four.
    Answer answer = ask(scene);
    check_consistent(scene, answer);
    CHECK_FALSE(answer.result.feasible);
    CHECK(answer.seat(3).missing);
    CHECK(answer.seat(3).reason == SeatReason::Occupied);
    CHECK(answer.match(12).reason == MatchReason::Pinned);
    CHECK(answer.socket_of(12) == 2);
    CHECK(answer.match(16).reason == MatchReason::NotEligible);
    CHECK(answer.result.matched == 3);
    // 2. The host commits them, and the free one with the lowest id to seat 3.
    Id waiting = no_id;
    for (const Match& match : answer.matches) {
        if (match.socket != no_id) {
            scene.commit(match.agent, match.socket);
        } else if (waiting == no_id && match.agent != 16) {
            waiting = match.agent;
        }
    }
    scene.commit(waiting, 3);
    answer = ask(scene);
    CHECK(answer.seat(3).agent == waiting);
    CHECK_FALSE(answer.result.feasible);
    // 3. The one at seat 1 is cancelled in the corridor; the seat gets somebody again, not the one
    // that waits at seat 3.
    const Id cancelled = answer.seat(1).agent;
    scene.put_in_corridor(cancelled, 1);
    CHECK(ask(scene).match(cancelled).reason == MatchReason::InCorridor);
    scene.agent(cancelled).docking.command = DockingCommand::Withdraw;
    scene.agent(cancelled).docking.seeking = false;
    answer = ask(scene);
    CHECK(answer.seat(1).agent != no_id);
    CHECK(answer.seat(1).agent != cancelled);
    CHECK(answer.seat(3).agent == waiting);
    // 4. Seat 3 opens.
    const Id second = answer.seat(1).agent;
    scene.commit(second, 1);
    scene.socket(3).state = SocketState::Open;
    answer = ask(scene);
    CHECK(answer.result.feasible);
    CHECK(answer.match(waiting).reason == MatchReason::Kept);
    // 5. Locked one after the other; no answer moves a locked one.
    std::array<Id, 4> crew{};
    for (Id k = 1; k <= 4; ++k) crew[k - 1] = answer.seat(k).agent;
    for (std::size_t k = 0; k < 4; ++k) {
        scene.lock(crew[k], static_cast<Id>(k) + 1);
        answer = ask(scene);
        for (std::size_t j = 0; j < 4; ++j) CHECK(answer.seat(j + 1).agent == crew[j]);
        CHECK(answer.match(crew[k]).reason == MatchReason::Locked);
        CHECK(answer.result.feasible);
    }
}

// ------------------------------------------------------------------------------------------
// In flight.

namespace {

struct Outcome {
    int changes = 0;       // agents whose socket is another one than at the call before
    int calls = 0;
    int infeasible = 0;
    double arrived = -1;   // s, all matched agents on their staging points
};

// Six drones fly to the four seats of a cassette under release A's step(), with slots where the
// staging points are, and assign() is asked at every coordination tick. The host does at once what
// it says. Sensor noise on what assign() sees.
Outcome fly_to_seats(double spin, std::uint64_t seed, double noise, double keep_price) {
    std::mt19937_64 random(seed);
    std::uniform_real_distribution<double> unit(-1, 1);
    std::normal_distribution<double> normal(0, 1);
    mini::World flight;
    Contact cassette = vessel(9, {0, 0, 0}, 15);
    cassette.velocity = {3, 0, 0};
    cassette.angular_velocity = {0, 0, spin};
    flight.contacts = {cassette};
    Group group;
    group.id = 1;
    group.style.cruise_speed = 4;
    group.frame.anchor_kind = Entity::Contact;
    group.frame.anchor = 9;
    group.frame.valid = true;
    flight.groups = {group};
    Scene scene;
    scene.policy.keep_price = keep_price;
    for (Id k = 1; k <= 4; ++k) {
        Socket socket = seat_at(k, 9);
        socket.position = {k <= 2 ? -5.0 : 5.0, k % 2 == 0 ? -5.55 : 5.55, -5.65};
        socket.axis = {0, 0, -1};
        socket.orientation = {1, 0, 0, 0};
        socket.required = true;
        scene.sockets.push_back(socket);
    }
    for (Id id = 11; id <= 16; ++id) {
        Agent agent = drone(id, {});
        for (bool clear = false; !clear;) {
            agent.position = Vec3{70 * unit(random), 70 * unit(random), -25 + 45 * unit(random)};
            clear = length(agent.position) > 30;
            for (const Agent& other : scene.agents) {
                clear = clear && length(other.position - agent.position) > 10;
            }
        }
        agent.velocity = {3, 0, 0};
        scene.agents.push_back(agent);
        agent.docking = {};
        agent.control_point = {};
        agent.group = 1;
        agent.has_slot = true;
        agent.slot = normalized(agent.position) * (length(agent.position) + 15);
        flight.agents.push_back(agent);
    }
    scene.contacts = flight.contacts;
    flight.start();
    Outcome outcome;
    std::vector<Id> before(6, no_id);
    while (flight.time() < 90 && outcome.arrived < 0) {
        Contact& owner = flight.contacts[0];
        owner.orientation = turned(Quat{}, owner.angular_velocity, flight.time());
        for (std::size_t i = 0; i < 6; ++i) {
            const auto jitter = [&] { return Vec3{normal(random), normal(random), normal(random)}; };
            scene.agents[i].position = flight.frames.back()[i].position + jitter() * noise;
            scene.agents[i].velocity = flight.frames.back()[i].velocity + jitter() * noise;
        }
        scene.contacts[0] = owner;
        const Answer answer = ask(scene);
        ++outcome.calls;
        outcome.infeasible += answer.result.feasible ? 0 : 1;
        bool all_there = true;
        for (std::size_t i = 0; i < 6; ++i) {
            const Id socket = answer.matches[i].socket;
            if (outcome.calls > 1 && socket != before[i]) ++outcome.changes;
            before[i] = socket;
            Docking& docking = scene.agents[i].docking;
            docking.socket = socket;
            docking.command =
                    socket != no_id ? DockingCommand::Approach : DockingCommand::None;
            if (socket == no_id) continue;
            const Socket& seat = scene.socket(socket);
            const d::SocketShape shape = d::shape_of_socket(seat);
            const Vec3 origin = d::seat_origin(shape, scene.agents[i].control_point);
            const Vec3 station =
                    origin + seat.axis * d::depth_at_distance(shape, origin, 15 + 3.3 + 4);
            flight.agents[i].slot = station;
            const Vec3 there = owner.position + rotate(owner.orientation, station);
            all_there = all_there && length(flight.frames.back()[i].position - there) < 0.5;
        }
        if (all_there) outcome.arrived = flight.time();
        for (int k = 0; k < mini::World::ratio; ++k) flight.step();
    }
    return outcome;
}

}  // namespace

TEST_CASE("assign: called at every tick of a flight, it does not flicker", "[assign][flight]") {
    // Not once, with noise of 0.3 and of 1 m and m/s on every coordinate. Without a keep price the
    // same flights change hundreds of times.
    int calls = 0;
    int free_changes = 0;
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
        for (const double spin : {0.0, 0.02, 0.05}) {
            for (const double noise : {0.3, 1.0}) {
                const Outcome outcome = fly_to_seats(spin, seed, noise, 5.0);
                INFO("seed " << seed << " spin " << spin << " noise " << noise << ": "
                             << outcome.changes << " changes in " << outcome.calls
                             << " calls, all on station after " << outcome.arrived);
                CHECK(outcome.changes == 0);
                CHECK(outcome.infeasible == 0);
                CHECK(outcome.arrived > 0);
                calls += outcome.calls;
            }
            free_changes += fly_to_seats(spin, seed, 1.0, 0.0).changes;
        }
    }
    CHECK(calls > 5000);
    CHECK(free_changes > 500);
}

TEST_CASE("assign: through the corridor and the latch nobody moves", "[assign]") {
    // Two drones go down two corridors by hand. Everything else about the world argues for other
    // matches: a drone without a seat hangs right beside each of them.
    Scene scene = two_and_two();
    scene.agents.push_back(drone(3, {25, 6, 0}));
    scene.agents.push_back(drone(4, {25, 406, 0}));
    scene.commit(1, 102);
    scene.commit(2, 101);
    scene.agent(1).position = {17, 400, 0};
    scene.agent(2).position = {17, 0, 0};
    const Quat docked = scene.sockets[0].orientation;
    scene.agent(1).orientation = scene.agent(2).orientation = docked;
    scene.put_in_corridor(1, 102);
    scene.put_in_corridor(2, 101);
    scene.policy.keep_price = 0;
    double before = infinity;
    for (double depth = 5.33; depth > 0; depth -= 0.025) {
        scene.agent(1).position.x = scene.agent(2).position.x = 11.67 + depth;
        const Answer answer = ask(scene);
        REQUIRE(answer.match(1).reason == MatchReason::InCorridor);
        REQUIRE(answer.socket_of(1) == 102);
        REQUIRE(answer.socket_of(2) == 101);
        REQUIRE((answer.match(1).arrival_alone < before || depth < 0.1));
        REQUIRE(answer.match(1).arrival_alone <= before);
        before = answer.match(1).arrival_alone;
    }
    scene.lock(1, 102);
    CHECK(ask(scene).match(1).reason == MatchReason::Locked);
    CHECK(ask(scene).socket_of(2) == 101);
}

TEST_CASE("assign: time of 256 by 256", "[.][assign][timing]") {
    std::mt19937_64 random(1);
    std::uniform_real_distribution<double> unit(-1, 1);
    for (const int kind : {0, 1, 2}) {
        // 0: 32 vessels with 8 seats, drones all about. 1: everybody in one place, one great tie.
        // 2: like 0, half the seats optional, commitments and traits.
        Scene scene;
        for (Id v = 0; v < 32; ++v) {
            const Vec3 at = kind == 1 ? Vec3{} : Vec3{300 * unit(random), 300 * unit(random), 0};
            scene.contacts.push_back(vessel(1000 + v, at, 15));
            scene.contacts.back().angular_velocity = {0, 0, 0.02};
            for (Id k = 0; k < 8; ++k) {
                Socket socket = seat_at(1 + 8 * v + k, 1000 + v);
                socket.required = kind != 2 || k % 2 == 0;
                socket.needs = kind == 2 && k < 4 ? 1 : 0;
                if (kind != 1) socket.position = {10, static_cast<double>(k) - 4, 0};
                scene.sockets.push_back(socket);
            }
        }
        for (Id id = 1; id <= 256; ++id) {
            const Vec3 at = kind == 1 ? Vec3{100, 0, 0}
                                      : Vec3{400 * unit(random), 400 * unit(random),
                                             100 * unit(random)};
            scene.agents.push_back(drone(id, at));
            scene.agents.back().docking.traits = id % 3 == 0 ? 0 : 1;
            if (kind == 2 && id % 2 == 0) scene.commit(id, id);
        }
        const Snapshot world = scene.snapshot();
        std::vector<std::byte> scratch(assign_bytes(256, 256));
        std::vector<Match> matches(256);
        std::vector<Seat> seats(256);
        std::vector<double> times;
        for (int k = 0; k < 21; ++k) {
            const auto start = std::chrono::steady_clock::now();
            const AssignResult result = assign(world, scene.config, *scene.memory, scene.policy,
                                               scratch, matches, seats);
            const auto end = std::chrono::steady_clock::now();
            REQUIRE(result.match_count == 256);
            times.push_back(std::chrono::duration<double, std::milli>(end - start).count());
        }
        std::sort(times.begin(), times.end());
        WARN("kind " << kind << ": median " << times[10] << " ms, worst " << times[20] << " ms");
    }
}
