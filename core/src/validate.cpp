// STUB. Module "validate": the public validate() of flightweave/validate.h and the checks of
// checks.h that step() shares with it. The signatures are final; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "checks.h"

namespace flightweave::detail {

void report(Validation& out, Problem problem, Entity entity, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(out);
    static_cast<void>(problem);
    static_cast<void>(entity);
    static_cast<void>(id);
}

bool is_capacity_problem(Problem problem) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(problem);
    return false;
}

void check_clock(const Clock& clock,
        const Config& config,
        const Memory& previous,
        Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(clock);
    static_cast<void>(config);
    static_cast<void>(previous);
    static_cast<void>(out);
}

void check_config(const Config& config, double dt, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(config);
    static_cast<void>(dt);
    static_cast<void>(out);
}

void check_agent(const Agent& agent, const Snapshot& world, double dt, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(world);
    static_cast<void>(dt);
    static_cast<void>(out);
}

void check_group(const Group& group, const Snapshot& world, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(group);
    static_cast<void>(world);
    static_cast<void>(out);
}

void check_contact(const Contact& contact, const Snapshot& world, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(contact);
    static_cast<void>(world);
    static_cast<void>(out);
}

void check_waypoint(const Waypoint& waypoint, std::uint32_t index, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(waypoint);
    static_cast<void>(index);
    static_cast<void>(out);
}

void check_proxy_sphere(const ProxySphere& sphere, std::uint32_t index, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(sphere);
    static_cast<void>(index);
    static_cast<void>(out);
}

void check_style(const Style& style, Id group, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(style);
    static_cast<void>(group);
    static_cast<void>(out);
}

void check_ids(const Snapshot& world,
        std::span<std::uint32_t> agent_order,
        std::span<std::uint32_t> group_order,
        std::span<std::uint32_t> contact_order,
        Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent_order);
    static_cast<void>(group_order);
    static_cast<void>(contact_order);
    static_cast<void>(out);
}

void check_capacity(const Snapshot& world, const Memory& previous, Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(previous);
    static_cast<void>(out);
}

void check_storage(const Snapshot& world,
        const Memory& previous,
        const Workspace& scratch,
        std::size_t output_capacity,
        Validation& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(previous);
    static_cast<void>(scratch);
    static_cast<void>(output_capacity);
    static_cast<void>(out);
}

}  // namespace flightweave::detail

namespace flightweave {

TickStatus Validation::status() const {
    // FLIGHTWEAVE_STUB: not implemented yet.
    return TickStatus::InvalidInput;
}

// Runs check_clock, check_config, check_capacity, check_ids (without scratch) and the
// per-entity checks, in the canonical order validate.h documents.
Validation validate(const Snapshot& world, const Config& config, const Memory& previous) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(config);
    static_cast<void>(previous);
    return {};
}

// The same, then check_storage.
Validation validate(const Snapshot& world, const Config& config, const Memory& previous,
                    const Workspace& scratch, std::size_t output_capacity) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(config);
    static_cast<void>(previous);
    static_cast<void>(scratch);
    static_cast<void>(output_capacity);
    return {};
}

}  // namespace flightweave
