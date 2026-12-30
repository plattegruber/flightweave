// The match itself (match.h): against exhaustive search over every one-to-one match, ties, least
// causes, and its running time on the largest table.
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "match.h"

namespace d = flightweave::detail;

namespace {

using Row = std::vector<std::uint32_t>;

struct Table {
    std::size_t seats = 0;
    std::size_t agents = 0;
    std::vector<std::int32_t> cost;
    std::vector<std::int64_t> price;

    std::int32_t at(std::size_t s, std::size_t a) const { return cost[s * agents + a]; }
};

struct Solution {
    Row agent_of;
    Row seat_of;
};

struct Space {
    std::vector<std::int64_t> u, v, distance, seat_distance;
    Row from, tree, next, agent_mark, seat_mark;
    d::MatchSpace view;

    // Filled with rubbish: nothing may depend on what was there.
    Space(std::size_t seats, std::size_t agents)
        : u(seats, -77), v(agents, 123), distance(agents, -5), seat_distance(seats, 9),
          from(agents, 7), tree(seats, 3), next(seats, 2), agent_mark(agents, 1),
          seat_mark(seats, 1) {
        view = {u, v, distance, seat_distance, from, tree, next, agent_mark, seat_mark};
    }
};

Solution solve(const Table& table, Space& space) {
    Solution out{Row(table.seats, 5), Row(table.agents, 5)};
    d::least_cost_match(table.cost, table.price, out.agent_of, out.seat_of, space.view);
    d::canonical_match(table.cost, table.price, out.agent_of, out.seat_of, space.view);
    return out;
}

Solution solve(const Table& table) {
    Space space(table.seats, table.agents);
    return solve(table, space);
}

std::int64_t sum_of(const Table& table, const Row& agent_of) {
    std::int64_t sum = 0;
    for (std::size_t s = 0; s < table.seats; ++s) {
        sum += agent_of[s] == d::no_match ? table.price[s] : table.at(s, agent_of[s]);
    }
    return sum;
}

bool one_to_one(const Table& table, const Solution& found) {
    std::size_t matched = 0;
    for (std::size_t s = 0; s < table.seats; ++s) {
        const std::uint32_t a = found.agent_of[s];
        if (a == d::no_match) continue;
        ++matched;
        if (a >= table.agents || found.seat_of[a] != s || table.at(s, a) == d::forbidden_pair) {
            return false;
        }
    }
    for (const std::uint32_t s : found.seat_of) {
        if (s != d::no_match) --matched;
    }
    return matched == 0;
}

// Every match there is. Rows in order, columns ascending and "empty" last: the first of the least
// sums is the lexicographically smallest list.
void search(const Table& table, std::size_t s, std::uint32_t used, std::int64_t sum, Row& list,
            std::int64_t& best, Row& best_list) {
    if (s == table.seats) {
        if (sum < best) {
            best = sum;
            best_list = list;
        }
        return;
    }
    for (std::uint32_t a = 0; a < table.agents; ++a) {
        if ((used >> a & 1U) != 0 || table.at(s, a) == d::forbidden_pair) continue;
        list[s] = a;
        search(table, s + 1, used | 1U << a, sum + table.at(s, a), list, best, best_list);
    }
    list[s] = d::no_match;
    search(table, s + 1, used, sum + table.price[s], list, best, best_list);
}

Table random_table(std::mt19937_64& random, std::size_t most_seats, std::size_t most_agents) {
    const auto pick = [&](std::uint64_t n) { return random() % n; };
    Table table;
    table.seats = 1 + pick(most_seats);
    table.agents = pick(most_agents + 1);
    // From two values, where nearly everything is a tie, to a million.
    const std::uint64_t spread = std::array<std::uint64_t, 5>{2, 3, 7, 5000, 1000000}[pick(5)];
    const std::uint64_t barred = pick(80);
    const std::int64_t optional = static_cast<std::int64_t>(pick(2 * spread));
    for (std::size_t k = 0; k < table.seats * table.agents; ++k) {
        table.cost.push_back(pick(100) < barred ? d::forbidden_pair
                                                : static_cast<std::int32_t>(pick(spread)));
    }
    for (std::size_t s = 0; s < table.seats; ++s) {
        const std::uint64_t kind = pick(10);
        table.price.push_back(kind < 4   ? d::required_price
                              : kind < 8 ? optional
                              : kind < 9 ? d::shut_price
                                         : 0);
        if (table.price.back() == 0) {  // settled: takes no part
            for (std::size_t a = 0; a < table.agents; ++a) {
                table.cost[s * table.agents + a] = d::forbidden_pair;
            }
        }
    }
    return table;
}

}  // namespace

TEST_CASE("match: equal to exhaustive search, list and all, on random small tables", "[match]") {
    std::mt19937_64 random(2024);
    std::size_t wrong_sum = 0;
    std::size_t wrong_list = 0;
    std::size_t broken = 0;
    std::size_t tied = 0;
    constexpr int cases = 60000;
    for (int k = 0; k < cases; ++k) {
        const Table table = random_table(random, 5, 6);
        const Solution found = solve(table);
        std::int64_t best = std::int64_t{1} << 62;
        Row list(table.seats, d::no_match);
        Row best_list;
        search(table, 0, 0, 0, list, best, best_list);
        if (!one_to_one(table, found)) ++broken;
        if (sum_of(table, found.agent_of) != best) ++wrong_sum;
        if (found.agent_of != best_list) ++wrong_list;
        // How often there was a tie to resolve: another least list, seen from the other end.
        Table mirrored = table;
        for (std::size_t s = 0; s < table.seats; ++s) {
            for (std::size_t a = 0; a < table.agents; ++a) {
                mirrored.cost[s * table.agents + a] = table.at(s, table.agents - 1 - a);
            }
        }
        Row other = solve(mirrored).agent_of;
        for (std::uint32_t& a : other) {
            if (a != d::no_match) a = static_cast<std::uint32_t>(table.agents) - 1 - a;
        }
        if (other != found.agent_of) ++tied;
    }
    INFO("tables with a tie: " << tied << " of " << cases);
    CHECK(broken == 0);
    CHECK(wrong_sum == 0);
    CHECK(wrong_list == 0);
    CHECK(tied > cases / 10);
}

TEST_CASE("match: the canonical list does not depend on which least match it starts from",
          "[match]") {
    // Rows given in another order are solved in another order, and end in another least match
    // with other potentials. Of the lists that belong to them the canonical one is the same.
    std::mt19937_64 random(7);
    std::size_t different = 0;
    std::size_t other_start = 0;
    for (int k = 0; k < 4000; ++k) {
        const Table table = random_table(random, 12, 14);
        Space space(table.seats, table.agents);
        Solution plain{Row(table.seats), Row(table.agents)};
        d::least_cost_match(table.cost, table.price, plain.agent_of, plain.seat_of, space.view);
        const Row before = plain.agent_of;
        d::canonical_match(table.cost, table.price, plain.agent_of, plain.seat_of, space.view);

        // Solve the rows backwards, then put match and potentials back in place.
        Table turned = table;
        for (std::size_t s = 0; s < table.seats; ++s) {
            const std::size_t t = table.seats - 1 - s;
            turned.price[t] = table.price[s];
            for (std::size_t a = 0; a < table.agents; ++a) {
                turned.cost[t * table.agents + a] = table.at(s, a);
            }
        }
        Space second(table.seats, table.agents);
        Solution back{Row(table.seats), Row(table.agents)};
        d::least_cost_match(turned.cost, turned.price, back.agent_of, back.seat_of, second.view);
        std::reverse(back.agent_of.begin(), back.agent_of.end());
        std::reverse(second.u.begin(), second.u.end());
        for (std::uint32_t& s : back.seat_of) {
            if (s != d::no_match) s = static_cast<std::uint32_t>(table.seats) - 1 - s;
        }
        if (back.agent_of != before) ++other_start;
        d::canonical_match(table.cost, table.price, back.agent_of, back.seat_of, second.view);
        if (back.agent_of != plain.agent_of) ++different;
    }
    CHECK(other_start > 400);
    CHECK(different == 0);
}

TEST_CASE("match: a least cause is the smallest closed set, one agent short", "[match]") {
    std::mt19937_64 random(99);
    std::size_t causes = 0;
    std::size_t larger = 0;
    for (int k = 0; k < 40000; ++k) {
        const Table table = random_table(random, 6, 6);
        Space space(table.seats, table.agents);
        const Solution found = solve(table, space);
        for (std::uint32_t seat = 0; seat < table.seats; ++seat) {
            if (table.price[seat] != d::required_price || found.agent_of[seat] != d::no_match) {
                continue;
            }
            ++causes;
            const std::uint32_t count = d::least_cause(table.cost, seat, found.seat_of, space.view);
            std::uint32_t marked = 0;
            std::uint32_t agents = 0;
            for (std::size_t s = 0; s < table.seats; ++s) {
                if (space.seat_mark[s] != 0) marked |= 1U << s;
            }
            for (std::size_t a = 0; a < table.agents; ++a) {
                if (space.agent_mark[a] != 0) agents |= 1U << a;
            }
            REQUIRE((marked >> seat & 1U) == 1U);
            REQUIRE(static_cast<std::uint32_t>(std::popcount(marked)) == count);
            // Hall: these seats are all required, the agents are all they can have, one too few.
            const auto who_could = [&](std::uint32_t set) {
                std::uint32_t out = 0;
                for (std::size_t s = 0; s < table.seats; ++s) {
                    for (std::size_t a = 0; a < table.agents; ++a) {
                        if ((set >> s & 1U) != 0 && table.at(s, a) != d::forbidden_pair) {
                            out |= 1U << a;
                        }
                    }
                }
                return out;
            };
            for (std::size_t s = 0; s < table.seats; ++s) {
                if ((marked >> s & 1U) != 0) REQUIRE(table.price[s] == d::required_price);
            }
            REQUIRE(who_could(marked) == agents);
            REQUIRE(static_cast<std::uint32_t>(std::popcount(agents)) == count - 1);
            if (count > 1) ++larger;
            // The smallest: no part of it that holds the seat is short of agents itself.
            for (std::uint32_t part = (marked - 1) & marked; part != 0;
                 part = (part - 1) & marked) {
                if ((part >> seat & 1U) == 0) continue;
                REQUIRE(std::popcount(who_could(part)) >= std::popcount(part));
            }
        }
    }
    CHECK(causes > 5000);
    CHECK(larger > 1000);
}

TEST_CASE("match: nothing to match", "[match]") {
    Table none;
    CHECK(solve(none).agent_of.empty());
    Table no_agents;
    no_agents.seats = 3;
    no_agents.price = {d::required_price, 5, 0};
    CHECK(solve(no_agents).agent_of == Row(3, d::no_match));
    Table no_seats;
    no_seats.agents = 2;
    CHECK(solve(no_seats).seat_of == Row(2, d::no_match));
}

TEST_CASE("match: the prices rank as promised at the ends of their ranges", "[match]") {
    // One required seat is worth an agent from every shut one.
    Table many;
    many.agents = 255;
    many.seats = 256;
    many.cost.assign(many.seats * many.agents, d::forbidden_pair);
    many.price.assign(many.seats, d::shut_price);
    many.price[255] = d::required_price;
    for (std::size_t s = 0; s < 255; ++s) many.cost[s * 255 + s] = 0;
    many.cost[255 * 255 + 7] = d::max_pair_cost;
    CHECK(solve(many).agent_of[255] == 7);
    CHECK(solve(many).agent_of[7] == d::no_match);

    // An agent stays in its shut seat 0 although that sends 255 others elsewhere, each at the
    // greatest cost there is. Seat s may have agent s or s + 1, seat 255 agent 0 or 1.
    Table table;
    table.agents = table.seats = 256;
    table.cost.assign(table.seats * table.agents, d::forbidden_pair);
    table.price.assign(table.seats, d::required_price);
    table.price[0] = d::shut_price;
    table.cost[0] = 0;
    for (std::size_t s = 1; s < 255; ++s) {
        table.cost[s * 256 + s] = 0;
        table.cost[s * 256 + s + 1] = d::max_pair_cost;
    }
    table.cost[255 * 256] = 0;
    table.cost[255 * 256 + 1] = d::max_pair_cost;
    const Solution found = solve(table);
    CHECK(found.agent_of[0] == 0);
    CHECK(found.agent_of[255] == 1);
    for (std::size_t s = 1; s < 255; ++s) REQUIRE(found.agent_of[s] == s + 1);
}

// The time is printed by the hidden case below; here only that the answer is the least one, which
// the potentials prove, on tables too large to search.
namespace {

std::vector<Table> large_tables(std::size_t n) {
    std::mt19937_64 random(5);
    std::uniform_real_distribution<double> unit(0, 1);
    const auto square = [&](auto&& value) {
        Table table;
        table.seats = table.agents = n;
        table.price.assign(n, d::required_price);
        for (std::size_t s = 0; s < n; ++s) {
            for (std::size_t a = 0; a < n; ++a) {
                table.cost.push_back(static_cast<std::int32_t>(value(s, a)));
            }
        }
        return table;
    };
    std::vector<std::array<double, 3>> from(n), to(n);
    for (auto& p : from) p = {100 * unit(random), 100 * unit(random), 100 * unit(random)};
    for (auto& p : to) p = {100 * unit(random) + 200, 100 * unit(random), 100 * unit(random)};
    std::vector<Table> out;
    out.push_back(square([&](std::size_t s, std::size_t a) {  // distances at 4 m/s
        double sum = 0;
        for (std::size_t k = 0; k < 3; ++k) sum += (from[a][k] - to[s][k]) * (from[a][k] - to[s][k]);
        return 250.0 * std::sqrt(sum);
    }));
    out.push_back(square([&](std::size_t, std::size_t) { return 60000.0 * unit(random); }));
    out.push_back(square([](std::size_t s, std::size_t a) {  // products: long paths
        return static_cast<double>((s + 1) * (a + 1));
    }));
    out.push_back(square([](std::size_t, std::size_t) { return 1000.0; }));      // one great tie
    out.push_back(square([&](std::size_t, std::size_t) { return random() % 3; }));
    out.push_back(square([n](std::size_t s, std::size_t a) {  // ties between products
        return static_cast<double>((s + 1) * (a + 1) / n);
    }));
    out.push_back(square([](std::size_t s, std::size_t a) {  // each wants the next one's seat
        return a <= s ? 1000.0 * static_cast<double>(s - a) : 1e9;
    }));
    out.push_back(square([](std::size_t s, std::size_t a) {  // on a line, seats ahead of agents
        return std::abs(static_cast<double>(s) * 1.0 - static_cast<double>(a) * 1.0 + 256) * 250;
    }));
    out.push_back(square([](std::size_t s, std::size_t a) {  // a triangle: one match only
        return a + s >= 255 ? 5.0 : static_cast<double>(d::forbidden_pair);
    }));
    out.push_back(square([](std::size_t s, std::size_t a) {  // the same for seats 1 to 255
        return a <= s ? 5.0 : static_cast<double>(d::forbidden_pair);
    }));
    out.back().price.assign(n, 3);  // and worth less than it costs, with a tie at the seat
    out.push_back(out[0]);          // half of them optional, a third of the pairs barred
    for (std::size_t s = 0; s < n; s += 2) out.back().price[s] = 70000;
    for (std::size_t k = 0; k < out.back().cost.size(); ++k) {
        if (random() % 3 == 0) out.back().cost[k] = d::forbidden_pair;
    }
    return out;
}

}  // namespace

TEST_CASE("match: 256 by 256, the potentials prove the match least", "[match]") {
    std::size_t index = 0;
    for (const Table& table : large_tables(256)) {
        INFO("table " << index++);
        Space space(table.seats, table.agents);
        const Solution found = solve(table, space);
        REQUIRE(one_to_one(table, found));
        std::size_t wrong = 0;
        for (std::size_t s = 0; s < table.seats; ++s) {
            if (space.u[s] > table.price[s]) ++wrong;
            if (found.agent_of[s] == d::no_match && space.u[s] != table.price[s]) ++wrong;
            for (std::size_t a = 0; a < table.agents; ++a) {
                if (table.at(s, a) == d::forbidden_pair) continue;
                const std::int64_t left = table.at(s, a) - space.u[s] - space.v[a];
                if (left < 0 || (found.agent_of[s] == a && left != 0)) ++wrong;
            }
        }
        for (std::size_t a = 0; a < table.agents; ++a) {
            if (space.v[a] > 0 || (found.seat_of[a] == d::no_match && space.v[a] != 0)) ++wrong;
        }
        CHECK(wrong == 0);
    }
}

TEST_CASE("match: time of 256 by 256", "[.][match][timing]") {
    std::size_t index = 0;
    for (const Table& table : large_tables(256)) {
        Space space(table.seats, table.agents);
        Solution found{Row(table.seats), Row(table.agents)};
        std::vector<double> first, both;
        for (int k = 0; k < 40; ++k) {
            const auto start = std::chrono::steady_clock::now();
            d::least_cost_match(table.cost, table.price, found.agent_of, found.seat_of, space.view);
            const auto middle = std::chrono::steady_clock::now();
            d::canonical_match(table.cost, table.price, found.agent_of, found.seat_of, space.view);
            const auto end = std::chrono::steady_clock::now();
            first.push_back(std::chrono::duration<double, std::milli>(middle - start).count());
            both.push_back(std::chrono::duration<double, std::milli>(end - start).count());
        }
        std::sort(first.begin(), first.end());
        std::sort(both.begin(), both.end());
        WARN("table " << index++ << ": least match " << first[20] << " ms, with canonical form "
                      << both[20] << " ms (median of 40), worst " << both[39] << " ms");
    }
}
