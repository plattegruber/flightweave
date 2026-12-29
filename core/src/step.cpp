// STUB. Module "step": the entry point, which only orchestrates the other modules. The
// signature is final; the body marked FLIGHTWEAVE_STUB rejects every tick until the pipeline
// below is wired up.
//
// THE PIPELINE (docs/design.md, "One tick"). Steps 1 and 2 have no effects; after step 2 the
// tick is certain to commit. "Ascending id" loops may not read anything another agent wrote
// in the same step, so their order cannot matter; only step 7 is sequential by design.
//
//   1. Reject early        previous and next the same object; workspace unbound; counts
//                          beyond capacity (checks.h: check_capacity, check_storage).
//   2. Validate            WorkspaceAccess::layout; order_by_id; check_clock, check_config,
//                          check_ids, check_agent / group / contact / waypoint /
//                          proxy_sphere. Any problem: next = previous, return the first.
//   3. Resolve             resolve_contacts, resolve_agents, resolve_groups, link_groups.
//   4. Membership          reconcile_agents into next.agents, reconcile_groups into
//                          next.groups; events.
//   5. Per agent, ascending id:
//                          update_authority, resolve_target, planning_limits, the rest
//                          velocity already certified (memory's if it has a plan, else the
//                          target's, else the present velocity), remainder_path and
//                          remainder_intent into World::contingency / intent; update_stall.
//   6. Per guided agent, ascending id:
//                          preferred_velocity (snapshot states and own latches only).
//   7. Per guided agent, in decision_order:
//                          select (collect_bodies, generate_candidates, evaluate); it
//                          replaces the agent's paths in the World with the chosen ones.
//   8. Per agent, ascending id:
//                          update_arrival; make_order or no_control_order into output[k];
//                          commit_plan or clear_plan.
//   9. Reports             fill_group_reports, tally, debug records (make_debug) into the
//                          sink, WorkspaceAccess::publish; write next's header (started,
//                          tick, dt, seed, frame_revision, counts).
#include "flightweave/step.h"

#include "arena.h"
#include "arrival.h"
#include "candidates.h"
#include "canonical.h"
#include "checks.h"
#include "detour.h"
#include "diagnostics.h"
#include "flock.h"
#include "hashing.h"
#include "planning_limits.h"
#include "membership.h"
#include "model.h"
#include "orders.h"
#include "path.h"
#include "preferred.h"
#include "progress.h"
#include "resolve.h"
#include "route.h"
#include "select.h"
#include "sides.h"
#include "sweep.h"

namespace flightweave {

Result step(const Snapshot& world, const Config& config, const Memory& previous, Memory& next,
            Workspace& scratch, std::span<Guidance> output) {
    // FLIGHTWEAVE_STUB: not implemented yet. Until it is, every tick is rejected the way a
    // real rejection works: nothing is written to `output` or to the workspace, and `next`
    // is left equal to `previous`.
    static_cast<void>(config);
    static_cast<void>(scratch);
    static_cast<void>(output);
    if (&next != &previous) {
        next = previous;
    }
    Result result;
    result.status = TickStatus::InvalidInput;
    result.committed = false;
    result.tick = world.clock.tick;
    result.problem = Problem::None;  // a real rejection always names a problem
    return result;
}

}  // namespace flightweave
