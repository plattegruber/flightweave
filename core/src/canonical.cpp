// Module "canonical": id order, duplicate detection, lookups and the decision order.
// Contracts are in canonical.h.
#include "canonical.h"

#include <cstddef>

namespace flightweave::detail {

namespace {

// In-place heap sort of `items` under the strict weak order `before`. O(n log n) in the
// worst case, no recursion and no allocation. Heap sort is not stable, so every `before`
// used here is a total order (it ends in a comparison of distinct indices): the result is
// then unique and cannot depend on how the sort happens to move elements.
template <typename Before>
void heap_sort(std::span<std::uint32_t> items, Before before) {
    const std::size_t n = items.size();
    if (n < 2) return;
    // Restores the max-heap property below `root` within items[0, end).
    const auto sift_down = [&](std::size_t root, std::size_t end) {
        const std::uint32_t moving = items[root];
        for (;;) {
            std::size_t child = 2 * root + 1;
            if (child >= end) break;
            if (child + 1 < end && before(items[child], items[child + 1])) ++child;
            if (!before(moving, items[child])) break;
            items[root] = items[child];
            root = child;
        }
        items[root] = moving;
    };
    for (std::size_t i = n / 2; i-- > 0;) sift_down(i, n);
    for (std::size_t end = n - 1; end > 0; --end) {
        const std::uint32_t top = items[0];
        items[0] = items[end];
        items[end] = top;
        sift_down(0, end);
    }
}

template <typename T>
void order_entities(std::span<const T> items, std::span<std::uint32_t> order) {
    // order.size() == items.size() is the contract; with a mismatch only the common prefix
    // of the input is ordered, so nothing is ever read or written out of range.
    const std::size_t n = items.size() < order.size() ? items.size() : order.size();
    const std::span<std::uint32_t> used = order.first(n);
    for (std::size_t i = 0; i < n; ++i) used[i] = static_cast<std::uint32_t>(i);
    heap_sort(used, [&](std::uint32_t a, std::uint32_t b) {
        const Id ia = items[a].id;
        const Id ib = items[b].id;
        return ia != ib ? ia < ib : a < b;
    });
}

template <typename T>
std::uint32_t first_duplicate_of(std::span<const T> items,
                                 std::span<const std::uint32_t> order) {
    for (std::size_t k = 1; k < order.size(); ++k) {
        const std::uint32_t a = order[k - 1];
        const std::uint32_t b = order[k];
        if (a >= items.size() || b >= items.size()) continue;  // not an order of `items`
        if (items[a].id == items[b].id) return static_cast<std::uint32_t>(k);
    }
    return npos;
}

// Binary search for `id` among `count` entries in ascending id; id_at(i) reads the i-th.
template <typename IdAt>
std::uint32_t find_id(std::size_t count, Id id, IdAt id_at) {
    std::size_t lo = 0;
    std::size_t hi = count;
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (id_at(mid) < id) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return lo < count && id_at(lo) == id ? static_cast<std::uint32_t>(lo) : npos;
}

}  // namespace

void order_by_id(std::span<const Agent> agents, std::span<std::uint32_t> order) {
    order_entities(agents, order);
}

void order_by_id(std::span<const Group> groups, std::span<std::uint32_t> order) {
    order_entities(groups, order);
}

void order_by_id(std::span<const Contact> contacts, std::span<std::uint32_t> order) {
    order_entities(contacts, order);
}

void order_by_id(std::span<const Socket> sockets, std::span<std::uint32_t> order) {
    order_entities(sockets, order);
}

std::uint32_t first_duplicate(std::span<const Agent> agents, std::span<const std::uint32_t> order) {
    return first_duplicate_of(agents, order);
}

std::uint32_t first_duplicate(std::span<const Group> groups, std::span<const std::uint32_t> order) {
    return first_duplicate_of(groups, order);
}

std::uint32_t first_duplicate(std::span<const Contact> contacts,
                              std::span<const std::uint32_t> order) {
    return first_duplicate_of(contacts, order);
}

std::uint32_t find_agent(std::span<const AgentView> agents, Id id) {
    return find_id(agents.size(), id, [&](std::size_t i) { return agents[i].in->id; });
}

std::uint32_t find_group(std::span<const GroupView> groups, Id id) {
    return find_id(groups.size(), id, [&](std::size_t i) { return groups[i].in->id; });
}

std::uint32_t find_contact(std::span<const ContactView> contacts, Id id) {
    return find_id(contacts.size(), id, [&](std::size_t i) { return contacts[i].in->id; });
}

std::uint32_t find_agent_memory(const Memory& memory, Id id) {
    // The count is clamped so that a Memory this library did not write cannot index past
    // the array.
    const std::size_t count =
        memory.agent_count < max_agents ? memory.agent_count : max_agents;
    return find_id(count, id, [&](std::size_t i) { return memory.agents[i].id; });
}

std::uint32_t find_group_memory(const Memory& memory, Id id) {
    const std::size_t count =
        memory.group_count < max_groups ? memory.group_count : max_groups;
    return find_id(count, id, [&](std::size_t i) { return memory.groups[i].id; });
}

std::uint32_t find_socket(std::span<const SocketView> sockets, Id id) {
    return find_id(sockets.size(), id, [&](std::size_t i) { return sockets[i].in->id; });
}

std::uint32_t find_dock_memory(const Memory& memory, Id agent) {
    const std::size_t count = memory.dock_count < max_agents ? memory.dock_count : max_agents;
    return find_id(count, agent, [&](std::size_t i) { return memory.docks[i].agent; });
}

std::uint32_t decision_order(std::span<const AgentView> agents, std::span<std::uint32_t> out) {
    // `out` is expected to hold every guided agent (the workspace sizes it for all agents);
    // a shorter one receives the first out.size() guided agents by id and orders those.
    std::size_t count = 0;
    for (std::size_t i = 0; i < agents.size() && count < out.size(); ++i) {
        if (agents[i].guided) out[count++] = static_cast<std::uint32_t>(i);
    }
    heap_sort(out.first(count), [&](std::uint32_t a, std::uint32_t b) {
        const std::int32_t pa = agents[a].in->priority;
        const std::int32_t pb = agents[b].in->priority;
        if (pa != pb) return pa > pb;  // higher priority decides first
        const Id ia = agents[a].in->id;
        const Id ib = agents[b].in->id;
        return ia != ib ? ia < ib : a < b;
    });
    return static_cast<std::uint32_t>(count);
}

}  // namespace flightweave::detail
