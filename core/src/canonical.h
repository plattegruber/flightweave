// Internal. Canonical order: everything is processed by ascending id, and decisions are taken
// in (priority descending, id ascending). Input array order never reaches any arithmetic.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/memory.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// Fills order[k] with the input index of the entity with the k-th smallest id.
// order.size() must equal the input size. In place, no allocation (heap sort); entities with
// equal ids (a rejected snapshot) are ordered by input index so the result is still defined.
void order_by_id(std::span<const Agent> agents, std::span<std::uint32_t> order);
void order_by_id(std::span<const Group> groups, std::span<std::uint32_t> order);
void order_by_id(std::span<const Contact> contacts, std::span<std::uint32_t> order);
void order_by_id(std::span<const Socket> sockets, std::span<std::uint32_t> order);

// Position in `order` of the first entity whose id equals its predecessor's, or npos.
std::uint32_t first_duplicate(std::span<const Agent> agents,
                              std::span<const std::uint32_t> order);
std::uint32_t first_duplicate(std::span<const Group> groups,
                              std::span<const std::uint32_t> order);
std::uint32_t first_duplicate(std::span<const Contact> contacts,
                              std::span<const std::uint32_t> order);

// Binary searches over the id-sorted views and memories; npos if absent.
std::uint32_t find_agent(std::span<const AgentView> agents, Id id);
std::uint32_t find_group(std::span<const GroupView> groups, Id id);
std::uint32_t find_contact(std::span<const ContactView> contacts, Id id);
std::uint32_t find_agent_memory(const Memory& memory, Id id);
std::uint32_t find_group_memory(const Memory& memory, Id id);
std::uint32_t find_socket(std::span<const SocketView> sockets, Id id);
std::uint32_t find_dock_memory(const Memory& memory, Id agent);

// The order in which guided agents decide: Agent::priority descending, then id ascending.
// Writes indices into `agents` for guided agents only and returns how many.
// An agent sees the new plan of everyone before it and the last plan of everyone after it.
std::uint32_t decision_order(std::span<const AgentView> agents, std::span<std::uint32_t> out);

}  // namespace flightweave::detail
