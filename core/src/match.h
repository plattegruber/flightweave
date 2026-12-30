// Internal, release B. Module "match": the least cost one-to-one match of agents to seats,
// exactly, in integers. It knows no geometry and no snapshot; assign.cpp prepares its input.
//
// Rows are seats, columns are agents, both in the order of their ids. cost[s * A + a] is in
// milliseconds, 0 .. max_pair_cost, or forbidden_pair. price[s] is what seat s costs empty. The
// objective of assign.h in one sum:
//   sum over filled seats of cost + sum over empty seats of price
// with three prices, each out of reach of what the ones below it can add up to. Two matches
// differ in at most 2 * max_agents = 512 filled seats, 1.2 * 10^9 ms each: less than 2^40.
//   price(open, required) = required_price = 2^52
//   price(shut, kept)     = shut_price     = 2^42; at most max_agents of them: 2^50
//   price(open, optional) = empty_price, in milliseconds
// (max_agents agents and 2^20 seats at most: admit() in roster.h checks.)
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace flightweave::detail {

inline constexpr std::int32_t forbidden_pair = 2147483647;
// 10^9 ms: larger estimates are cut off there (11 days).
inline constexpr std::int32_t max_pair_cost = 1000000000;
inline constexpr std::int64_t required_price = std::int64_t{1} << 52;
// What it costs to take an agent from the shut seat it is committed to: more than any time, less
// than an open required seat.
inline constexpr std::int64_t shut_price = std::int64_t{1} << 42;
inline constexpr std::uint32_t no_match = 0xffffffffu;

// Caller's storage; S = seats, A = agents.
struct MatchSpace {
    std::span<std::int64_t> seat_potential;   // S
    std::span<std::int64_t> agent_potential;  // A
    std::span<std::int64_t> distance;         // A
    std::span<std::int64_t> seat_distance;    // S
    std::span<std::uint32_t> from;            // A, the row through which a column was reached
    std::span<std::uint32_t> tree;            // S, rows in the tree in order of arrival
    std::span<std::uint32_t> next;            // S, canonical form: the column a row passes on to
    std::span<std::uint32_t> agent_mark;      // A
    std::span<std::uint32_t> seat_mark;       // S
};

// Fills agent_of (S entries) and seat_of (A entries), no_match for none. Shortest augmenting
// paths with potentials: rows in ascending order, for each a Dijkstra over columns in which every
// row reached may also end the path by staying empty at its price; O(A) per row reached, O(S^2 A)
// in all. Ties inside do not matter, canonical_match() removes them.
void least_cost_match(std::span<const std::int32_t> cost, std::span<const std::int64_t> price,
                      std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                      MatchSpace& space);

// Of all matches with that sum, the one whose list (agent of seat 0, of seat 1, ...) is smallest,
// no_match counting as largest. For each row in turn: among pairs with cost = seat potential +
// agent potential, the smallest column that the rows after it can do without, found by one search
// backwards from the column it has and, if that one may be left without a seat (its potential is
// 0), from the columns nobody has and from the rows that may be empty at no cost. O(S A) per row,
// O(A) for a row without a tie.
void canonical_match(std::span<const std::int32_t> cost, std::span<const std::int64_t> price,
                     std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                     MatchSpace& space);

// Why `seat`, required and empty in a least cost match, is empty: the smallest set T of seats
// that contains it and is closed under "an agent that could sit here sits there". The agents that
// could sit in T are |T| - 1. Marks T in space.seat_mark and those agents in space.agent_mark (1,
// else 0) and returns |T|. Pairs count whatever they cost. O(S A).
std::uint32_t least_cause(std::span<const std::int32_t> cost, std::uint32_t seat,
                          std::span<const std::uint32_t> seat_of, MatchSpace& space);

}  // namespace flightweave::detail
