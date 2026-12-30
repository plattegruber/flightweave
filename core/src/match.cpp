// Module "match", release B: the least cost one-to-one match, exactly, in integers. Contracts are
// in match.h.
//
// THE DUAL. Every seat s has a potential u, every agent a one v, with
//   u[s] + v[a] <= cost(s, a)    equal where a sits in s
//   u[s] <= price[s]             equal where s is empty
//   v[a] <= 0                    0 where a has no seat
// A match and potentials like that prove each other least, and ANY least match goes with ANY such
// potentials. canonical_match() lives on that: it walks the pairs that are tight and nothing else.
#include "match.h"

namespace flightweave::detail {

namespace {

inline constexpr std::int64_t unreached = std::int64_t{1} << 60;

// Whether the pair costs exactly what the potentials say: only such pairs are in a least match.
bool is_tight(std::span<const std::int32_t> cost, std::size_t agents, const MatchSpace& space,
              std::size_t seat, std::size_t agent) {
    const std::int32_t c = cost[seat * agents + agent];
    return c != forbidden_pair &&
           space.seat_potential[seat] + space.agent_potential[agent] == std::int64_t{c};
}

// Takes the column of `row` away from it, if the rows after it can take it over without the sum
// growing: a search from that column to one of potential 0 or to an empty row. Changes the match
// and returns true, or changes nothing.
bool drop_agent(std::span<const std::int32_t> cost, std::span<std::uint32_t> agent_of,
                std::span<std::uint32_t> seat_of, MatchSpace& space, std::size_t row) {
    const std::size_t seats = agent_of.size();
    const std::size_t agents = seat_of.size();
    std::uint32_t taker = no_match;   // the row that ends the chain, if it was empty
    std::uint32_t loose = no_match;   // the column that ends it, if one is left without a seat
    if (space.agent_potential[agent_of[row]] == 0) {
        loose = agent_of[row];
    } else {
        for (std::size_t s = row + 1; s < seats; ++s) space.seat_mark[s] = 0;
        std::size_t found = 0;
        space.from[found++] = agent_of[row];
        for (std::size_t k = 0; k < found && taker == no_match && loose == no_match; ++k) {
            const std::uint32_t column = space.from[k];
            for (std::size_t s = row + 1; s < seats; ++s) {
                if (space.seat_mark[s] != 0 || agent_of[s] == column ||
                    !is_tight(cost, agents, space, s, column)) {
                    continue;
                }
                space.seat_mark[s] = 1;
                space.next[s] = column;
                if (agent_of[s] == no_match) {
                    taker = static_cast<std::uint32_t>(s);
                    break;
                }
                space.from[found++] = agent_of[s];
                if (space.agent_potential[agent_of[s]] == 0) {
                    loose = agent_of[s];
                    break;
                }
            }
        }
        if (taker == no_match && loose == no_match) return false;
    }
    // Back along the chain: every row takes the column it was reached through.
    if (loose != no_match) {
        taker = seat_of[loose];
        seat_of[loose] = no_match;
    }
    while (taker != row) {
        const std::uint32_t column = space.next[taker];
        const std::uint32_t before = seat_of[column];
        agent_of[taker] = column;
        seat_of[column] = taker;
        taker = before;
    }
    agent_of[row] = no_match;
    return true;
}

// A first match and first potentials: every seat in turn takes what costs it least, and raises the
// price of that agent (lowers its potential) by what the next best would have cost more. Whoever
// sat there looks again. It keeps the three conditions above, and in two rounds it leaves few seats
// for the search. agent_of and `waiting` (rows still without an answer) are filled.
std::size_t first_offers(std::span<const std::int32_t> cost, std::span<const std::int64_t> price,
                         std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                         MatchSpace& space, std::span<std::uint32_t> waiting) {
    const std::size_t seats = agent_of.size();
    const std::size_t agents = seat_of.size();
    std::int64_t* const potential = space.agent_potential.data();
    std::size_t count = seats;
    for (std::size_t s = 0; s < seats; ++s) waiting[s] = static_cast<std::uint32_t>(s);
    for (int round = 0; round < 2; ++round) {
        std::size_t left = 0;
        for (std::size_t k = 0; k < count; ++k) {
            const std::uint32_t s = waiting[k];
            const std::int32_t* const line = cost.data() + std::size_t{s} * agents;
            // Staying empty is an offer like the others.
            std::int64_t least = price[s];
            std::int64_t second = unreached;
            std::uint32_t column = no_match;
            for (std::size_t a = 0; a < agents; ++a) {
                if (line[a] == forbidden_pair) continue;
                const std::int64_t offer = line[a] - potential[a];
                if (offer < least) {
                    second = least;
                    least = offer;
                    column = static_cast<std::uint32_t>(a);
                } else if (offer < second) {
                    second = offer;
                }
            }
            if (column == no_match) {
                space.seat_potential[s] = price[s];
                continue;
            }
            space.seat_potential[s] = second;
            potential[column] -= second - least;
            const std::uint32_t before = seat_of[column];
            seat_of[column] = s;
            agent_of[s] = column;
            if (before != no_match) {
                agent_of[before] = no_match;
                waiting[left++] = before;  // left <= k: never over one still to be read
            }
        }
        count = left;
    }
    return count;
}

}  // namespace

void least_cost_match(std::span<const std::int32_t> cost, std::span<const std::int64_t> price,
                      std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                      MatchSpace& space) {
    const std::size_t seats = agent_of.size();
    const std::size_t agents = seat_of.size();
    for (std::size_t s = 0; s < seats; ++s) {
        agent_of[s] = no_match;
        space.seat_potential[s] = 0;
    }
    for (std::size_t a = 0; a < agents; ++a) {
        seat_of[a] = no_match;
        space.agent_potential[a] = 0;
    }
    std::int64_t* const distance = space.distance.data();
    std::int64_t* const potential = space.agent_potential.data();
    std::uint32_t* const from = space.from.data();
    // The columns not yet in the tree are columns[0 .. open), the others stand behind them.
    std::uint32_t* const columns = space.agent_mark.data();

    const std::span<std::uint32_t> waiting = space.next;
    const std::size_t count = first_offers(cost, price, agent_of, seat_of, space, waiting);
    for (std::size_t w = 0; w < count; ++w) {
        const std::size_t row = waiting[w];
        space.seat_potential[row] = 0;
        for (std::size_t a = 0; a < agents; ++a) {
            distance[a] = unreached;
            columns[a] = static_cast<std::uint32_t>(a);
        }
        std::size_t open = agents;
        // The rows of the tree, in order of their distance. A row may end the path by staying
        // empty: `empty_at` is the least that costs so far, `empty_row` who does it.
        std::size_t tree = 0;
        std::size_t last = row;
        space.tree[tree++] = static_cast<std::uint32_t>(row);
        space.seat_distance[row] = 0;
        std::int64_t empty_at = price[row] - space.seat_potential[row];
        std::size_t empty_row = row;
        std::int64_t length = 0;      // of the shortest path found
        std::size_t end = agents;     // the free column it ends in; agents: in empty_row
        for (;;) {
            const std::int32_t* const line = cost.data() + last * agents;
            const std::int64_t base = space.seat_distance[last] - space.seat_potential[last];
            // The inner loop of it all. Without branches, by masks: which way each comparison goes
            // is chance, and guessing it wrong costs more than the rest. A mask is -1 where the
            // difference is negative, else 0. (A barred column may end up a little below
            // `unreached`; it stays far above every empty_at, which is all that is asked of it.)
            std::int64_t nearest = unreached;
            for (std::size_t k = 0; k < open; ++k) {
                const std::size_t a = columns[k];
                const std::int64_t barred = line[a] == forbidden_pair ? unreached : 0;
                const std::int64_t so_far = distance[a];
                const std::int64_t gain = base + line[a] - potential[a] + barred - so_far;
                const std::int64_t mask = gain >> 63;
                const std::int64_t now = so_far + (gain & mask);
                distance[a] = now;
                from[a] ^= (from[a] ^ static_cast<std::uint32_t>(last)) &
                           static_cast<std::uint32_t>(mask);
                nearest = now < nearest ? now : nearest;
            }
            if (nearest >= empty_at) {
                length = empty_at;
                break;
            }
            std::size_t place = 0;
            while (place < open && distance[columns[place]] != nearest) ++place;
            const std::size_t column = columns[place];
            if (seat_of[column] == no_match) {
                length = nearest;
                end = column;
                break;
            }
            --open;
            columns[place] = columns[open];
            columns[open] = static_cast<std::uint32_t>(column);
            last = seat_of[column];
            space.seat_distance[last] = nearest;
            space.tree[tree++] = static_cast<std::uint32_t>(last);
            const std::int64_t empty = nearest + price[last] - space.seat_potential[last];
            if (empty < empty_at) {
                empty_at = empty;
                empty_row = last;
            }
        }
        for (std::size_t t = 0; t < tree; ++t) {
            const std::size_t s = space.tree[t];
            space.seat_potential[s] += length - space.seat_distance[s];
        }
        for (std::size_t k = open; k < agents; ++k) {
            potential[columns[k]] -= length - distance[columns[k]];
        }
        // Along the path, back to `row`: every column goes to the row it was reached from.
        std::uint32_t column = end < agents ? static_cast<std::uint32_t>(end) : no_match;
        if (column == no_match) {
            column = agent_of[empty_row];
            agent_of[empty_row] = no_match;
        }
        while (column != no_match) {
            const std::uint32_t s = from[column];
            const std::uint32_t passed_on = agent_of[s];
            agent_of[s] = column;
            seat_of[column] = s;
            column = passed_on;
        }
    }
}

void canonical_match(std::span<const std::int32_t> cost, std::span<const std::int64_t> price,
                     std::span<std::uint32_t> agent_of, std::span<std::uint32_t> seat_of,
                     MatchSpace& space) {
    const std::size_t seats = agent_of.size();
    const std::size_t agents = seat_of.size();
    const std::span<std::uint32_t> available = space.agent_mark;  // 1: `row` could have it
    const std::span<std::uint32_t> queue = space.from;            // columns, as found
    for (std::size_t row = 0; row < seats; ++row) {
        // The columns worth looking at: tight, smaller than the present one, and not fixed to a
        // row before this one. Without ties there is none, and nothing else to do.
        const std::uint32_t present = agent_of[row];
        std::size_t limit = present == no_match ? agents : present;
        std::size_t best = 0;
        const auto next_candidate = [&](std::size_t a) {
            while (a < limit && !((seat_of[a] == no_match || seat_of[a] > row) &&
                                  is_tight(cost, agents, space, row, a))) {
                ++a;
            }
            return a;
        };
        best = next_candidate(0);
        if (best == limit) continue;

        // Can the others do without `row`, that is take over the agent it has? One of potential 0
        // may be left without a seat; any other must go to a row after this one that is empty, or
        // that can in turn do without the one it has. If so it is done at once, and `row` is as if
        // it had been empty: the way back is among those the search below finds.
        bool dropped = present == no_match;
        if (!dropped) {
            dropped = drop_agent(cost, agent_of, seat_of, space, row);
            if (dropped) limit = std::size_t{present} + 1;
        }

        // Backwards from what a row after this one may be given instead of the column it has: a
        // column nobody has, or none at all; or, if the others cannot do without `row`, only the
        // one it gives up.
        std::size_t found = 0;
        for (std::size_t a = 0; a < agents; ++a) {
            const bool start = dropped ? seat_of[a] == no_match : a == present;
            available[a] = start ? 1 : 0;
            if (start) queue[found++] = static_cast<std::uint32_t>(a);
        }
        std::size_t left = 0;  // rows not reached yet
        for (std::size_t s = row + 1; s < seats; ++s) {
            space.seat_mark[s] = 0;
            if (agent_of[s] == no_match) continue;
            if (dropped && space.seat_potential[s] == price[s]) {
                space.seat_mark[s] = 1;
                space.next[s] = no_match;
                available[agent_of[s]] = 1;
                queue[found++] = agent_of[s];
            } else {
                ++left;
            }
        }
        for (std::size_t k = 0; k < found && left > 0 && available[best] == 0; ++k) {
            const std::uint32_t column = queue[k];
            for (std::size_t s = row + 1; s < seats; ++s) {
                if (space.seat_mark[s] != 0 || agent_of[s] == no_match) continue;
                if (!is_tight(cost, agents, space, s, column)) continue;
                space.seat_mark[s] = 1;
                space.next[s] = column;
                available[agent_of[s]] = 1;
                queue[found++] = agent_of[s];
                --left;
            }
        }
        while (best < limit && available[best] == 0) best = next_candidate(best + 1);
        if (best == limit) continue;

        if (!dropped) seat_of[present] = no_match;
        std::uint32_t taker = static_cast<std::uint32_t>(row);
        std::uint32_t column = static_cast<std::uint32_t>(best);
        while (taker != no_match) {
            const std::uint32_t before = column == no_match ? no_match : seat_of[column];
            agent_of[taker] = column;
            if (column != no_match) seat_of[column] = taker;
            taker = before;
            if (taker != no_match) column = space.next[taker];
        }
    }
}

std::uint32_t least_cause(std::span<const std::int32_t> cost, std::uint32_t seat,
                          std::span<const std::uint32_t> seat_of, MatchSpace& space) {
    const std::size_t agents = seat_of.size();
    for (std::uint32_t& mark : space.seat_mark) mark = 0;
    for (std::uint32_t& mark : space.agent_mark) mark = 0;
    std::uint32_t count = 0;
    space.seat_mark[seat] = 1;
    space.tree[count++] = seat;
    for (std::uint32_t k = 0; k < count; ++k) {
        const std::int32_t* const line = cost.data() + std::size_t{space.tree[k]} * agents;
        for (std::size_t a = 0; a < agents; ++a) {
            if (line[a] == forbidden_pair || space.agent_mark[a] != 0) continue;
            space.agent_mark[a] = 1;
            const std::uint32_t taken = seat_of[a];
            if (taken != no_match && space.seat_mark[taken] == 0) {
                space.seat_mark[taken] = 1;
                space.tree[count++] = taken;
            }
        }
    }
    return count;
}

}  // namespace flightweave::detail
