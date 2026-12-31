// Module "select": bodies, checks I / F / N, tiers, cost, the comparison rule and the
// sequential selection. See select.h for the contract and docs/design.md, section 4.7.
//
// Notes on how the contract is met here.
//
//  * Check I "for all time" is swept over [0, max(rest time of both paths)]. Two contingencies
//    with the same rest velocity do not move relative to each other once both are at rest, so
//    that interval holds the infimum over all time; stopping there keeps rounding in the two
//    final velocities (1e-16 m/s apart) from being extrapolated to infinity.
//  * A body "limits" a candidate only if it fails a check or comes inside the comfort gap of
//    check N. Positive margins of bodies that pass are never recorded, which is what makes the
//    culls result-neutral for the limiter and the diagnosis as well as for tier and cost.
//  * Check N sweeps are refined against the comfort gap (the larger threshold), so a gap
//    reported below comfort is accurate to the sweep tolerance and a culled body could not
//    have produced a comfort term.
//  * Before a pair is swept its bounds are asked whether it is certainly clear (bounds.h): most
//    pairs are, and nothing is read of a clear sweep but that. No result depends on it.
//  * select() defers the culls until a second candidate has to be evaluated: in open space the
//    preferred manoeuvre is the only one looked at, and culling would cost as many tests as it
//    saves.
//  * After an agent has decided, world.agents[agent].rest_velocity is set to the rest velocity
//    of the contingency it published, so that agents deciding later classify it (check I or
//    F) by the plan they actually see.
#include "select.h"

#include <cmath>
#ifdef FLIGHTWEAVE_VERIFY_BOUNDS
#include <cstdlib>
#endif

#include "bounds.h"
#include "dock.h"
#include "path.h"
#include "planning_limits.h"
#include "sides.h"

namespace flightweave::detail {

namespace {

// A cull must leave room for the one-sided error of the sweeps it replaces: a refined piece
// reports at most two tolerances less than the true gap. It must also leave room for the
// certification margin below, which check I adds to what a new contingency is asked for and
// the cull's own threshold does not hold. Four tolerances together; with none, a body the
// cull dropped fails the check it was dropped from (tests/test_selection.cpp, [cull]). (The
// test the culls are made with holds back clear_tolerances more of its own, bounds.h.)
constexpr double cull_tolerances = 5.0;
// Check I asks a NEW contingency for this many sweep tolerances more than the required gap;
// `keep` is asked for the required gap itself. A sweep's bound can sit up to two tolerances
// under the true gap, and by how much depends on where its pieces fall, which differs when
// the same path is swept again a tick later from its new starting point. With this margin a
// path that was certified once still shows the required gap when it is swept again as
// `keep`, so the induction survives the sweep's own error and rounding; without it nothing
// rules out that a plan certified at the limit reports a lost invariant a tick later. That
// is what the sweep's contract allows, not something that was seen to happen: with the
// margin at zero the scan in tests/test_selection.cpp ([certify]) loses none of 67760
// remainders, and the A01 crossing flies with the same smallest gap. The tests there pin
// the margin's size and its sign.
constexpr double certify_tolerances = 2.0;
constexpr double certify_epsilon = 1e-9;  // m, covers rounding in a re-based path
// Bounds on what candidates can do are widened by this factor so that a candidate sitting
// exactly on a limit is still covered after rounding.
constexpr double bound_slack = 1.0 + 1e-9;
constexpr std::int64_t max_priority_steps = 8;

double larger(double a, double b) { return a > b ? a : b; }
double smaller(double a, double b) { return a < b ? a : b; }

// -1, 0, +1; costs within 1e-9 relative and 1e-12 absolute are equal.
int compare_cost(double a, double b) {
    const double scale = larger(std::fabs(a), std::fabs(b));
    const double tolerance = larger(1e-9 * scale, 1e-12);
    if (a < b - tolerance) {
        return -1;
    }
    if (a > b + tolerance) {
        return 1;
    }
    return 0;
}

// --- Other bodies ------------------------------------------------------------------------

struct Kinematics {
    Id id = no_id;
    Vec3 position{};
    Vec3 velocity{};
    double radius = 0;  // m, proxy radius now (growth accrued over a contact's age included)
};

Kinematics kinematics(const World& world, BodyRef ref) {
    Kinematics k;
    if (ref.kind == Entity::Agent) {
        const AgentView& a = world.agents[ref.index];
        k.id = a.in->id;
        k.position = a.position;
        k.velocity = a.velocity;
        k.radius = a.radius;
    } else {
        const ContactView& c = world.contacts[ref.index];
        k.id = c.in->id;
        k.position = c.position;
        k.velocity = c.velocity;
        k.radius = c.radius + c.age_growth;
    }
    return k;
}

Path contact_path(const ContactView& c) {
    return constant_velocity_path(c.position, c.velocity, c.radius + c.age_growth, c.growth,
                                  c.growth2);
}

// The plan (contingency) and the announced motion (intent) of another body. Agents' paths
// live in the world; a contact's is built into `storage`.
const Path& contingency_of(const World& world, BodyRef ref, Path& storage) {
    if (ref.kind == Entity::Agent) {
        return world.contingency[ref.index];
    }
    storage = contact_path(world.contacts[ref.index]);
    return storage;
}

const Path& intent_of(const World& world, BodyRef ref, Path& storage) {
    if (ref.kind == Entity::Agent) {
        return world.intent[ref.index];
    }
    storage = contact_path(world.contacts[ref.index]);
    return storage;
}

// --- Compound proxies ----------------------------------------------------------------------
//
// A body given with proxy spheres is the union of those spheres, fixed to it at the attitude
// of the snapshot; its bounding radius holds them all (validated). Every check sweeps the
// bounding spheres first and the sphere pairs only when those do not show the gap, so a
// scene of plain spheres costs what it did and is decided bit for bit as before.

struct Shape {
    std::span<const ProxySphere> spheres;  // body axes; empty: the bounding sphere is the body
    Quat orientation{};                    // body axes to reference axes
    double radius = 0;                     // m, the bounding radius
};

Shape shape_of(const World& world, BodyRef ref) {
    Shape shape;
    std::uint32_t first = 0;
    std::uint32_t count = 0;
    if (ref.kind == Entity::Agent) {
        const AgentView& a = world.agents[ref.index];
        first = a.first_sphere;
        count = a.sphere_count;
        shape.radius = a.radius;
        if (a.in != nullptr) {
            shape.orientation = a.in->orientation;
        }
    } else {
        const ContactView& c = world.contacts[ref.index];
        first = c.first_sphere;
        count = c.sphere_count;
        shape.radius = c.radius;
        if (c.in != nullptr) {
            shape.orientation = c.in->orientation;
        }
    }
    if (count > 0 && first <= world.proxy_spheres.size() &&
        count <= world.proxy_spheres.size() - first) {
        shape.spheres = world.proxy_spheres.subspan(first, count);
    }
    return shape;
}

// The spheres of `shape` riding `path`, in reference axes, written to the front of `out`
// (which must hold them). Whatever the path's radius carries beyond the bounding radius (a
// hold allowance, the growth a contact accrued over its age) is added to every sphere.
std::span<const SphereAt> place_spheres(const Shape& shape, const Path& path,
                                        std::span<SphereAt> out) {
    const double extra = path.radius - shape.radius;
    for (std::size_t k = 0; k < shape.spheres.size(); ++k) {
        out[k].offset = rotate(shape.orientation, shape.spheres[k].center);
        out[k].radius = shape.spheres[k].radius + extra;
    }
    return out.first(shape.spheres.size());
}

// Both bodies' spheres in the world's scratch. False if they do not fit (a World built
// without scratch): the pair is then checked as bounding spheres, which is conservative.
bool place_pair(const World& world, const Shape& mine, const Path& a, const Shape& theirs,
                const Path& b, std::span<const SphereAt>& a_spheres,
                std::span<const SphereAt>& b_spheres) {
    const std::size_t mine_count = mine.spheres.size();
    const std::size_t theirs_count = theirs.spheres.size();
    if (world.sphere_scratch.size() < mine_count ||
        world.sphere_scratch.size() - mine_count < theirs_count) {
        return false;
    }
    a_spheres = place_spheres(mine, a, world.sphere_scratch.first(mine_count));
    b_spheres = place_spheres(theirs, b, world.sphere_scratch.subspan(mine_count, theirs_count));
    return true;
}

// sweep() of two bodies with their proxies. With `shortcut` the bounding spheres are swept
// first, and if they show the gap with two tolerances to spare the spheres are not looked
// at. That is result-neutral: the spheres lie inside the bounding spheres, so every sphere
// pair then truly has that gap, and a sweep whose pair truly has two tolerances more than
// it is asked for reports it clear (its bound is at most one tolerance under the truth
// where it does not show the gap outright). Callers use nothing but `clear` of a clear
// result. Without the shortcut the same answer is reached the long way; the tests compare.
Clearance pair_sweep(const World& world, const Shape& mine, const Path& a, const Shape& theirs,
                     const Path& b, double t_end, double required, bool shortcut,
                     std::uint32_t& pair_checks) {
    const double tolerance = world.config->safety.sweep_tolerance;
    if (mine.spheres.empty() && theirs.spheres.empty()) {
        ++pair_checks;
        return sweep(a, b, 0.0, t_end, required, tolerance);
    }
    std::span<const SphereAt> a_spheres;
    std::span<const SphereAt> b_spheres;
    if (!place_pair(world, mine, a, theirs, b, a_spheres, b_spheres)) {
        ++pair_checks;
        return sweep(a, b, 0.0, t_end, required, tolerance);
    }
    if (shortcut) {
        const double served = tolerance > 1e-6 ? tolerance : 1e-6;  // sweep.h, limits
        const Clearance whole = sweep(a, b, 0.0, t_end, required + 2.0 * served, tolerance);
        ++pair_checks;
        if (whole.clear) {
            return whole;
        }
    }
    const std::size_t pairs = (a_spheres.empty() ? 1 : a_spheres.size()) *
                              (b_spheres.empty() ? 1 : b_spheres.size());
    pair_checks += static_cast<std::uint32_t>(pairs);
    return sweep_spheres(a, a_spheres, b, b_spheres, 0.0, t_end, required, tolerance);
}

// Surface gap of the pair at the start of both paths.
double present_gap(const World& world, const Shape& mine, const Path& a, const Shape& theirs,
                   const Path& b) {
    const double bounding =
            length(a.position - b.position) - (radius_at(a, 0.0) + radius_at(b, 0.0));
    if (mine.spheres.empty() && theirs.spheres.empty()) {
        return bounding;
    }
    std::span<const SphereAt> a_spheres;
    std::span<const SphereAt> b_spheres;
    if (!place_pair(world, mine, a, theirs, b, a_spheres, b_spheres)) {
        return bounding;
    }
    const SphereAt whole_a{Vec3{}, a.radius};
    const SphereAt whole_b{Vec3{}, b.radius};
    const std::size_t a_count = a_spheres.empty() ? 1 : a_spheres.size();
    const std::size_t b_count = b_spheres.empty() ? 1 : b_spheres.size();
    double least = infinity;
    for (std::size_t i = 0; i < a_count; ++i) {
        const SphereAt& sa = a_spheres.empty() ? whole_a : a_spheres[i];
        for (std::size_t j = 0; j < b_count; ++j) {
            const SphereAt& sb = b_spheres.empty() ? whole_b : b_spheres[j];
            const double gap = length((a.position + sa.offset) - (b.position + sb.offset)) -
                               (sa.radius + sb.radius);
            if (gap < least) {
                least = gap;
            }
        }
    }
    return least;
}

// Surface gap of the pair `seconds` into both paths, and the rate at which the centres
// approach as the paths begin (never negative).
double gap_at(const World& world, const Shape& mine, const Path& a, const Shape& theirs,
              const Path& b, double seconds) {
    const Vec3 pa = state_at(a, seconds).position;
    const Vec3 pb = state_at(b, seconds).position;
    const double ra = radius_at(a, seconds);
    const double rb = radius_at(b, seconds);
    const double bounding = length(pa - pb) - (ra + rb);
    if (mine.spheres.empty() && theirs.spheres.empty()) {
        return bounding;
    }
    std::span<const SphereAt> a_spheres;
    std::span<const SphereAt> b_spheres;
    if (!place_pair(world, mine, a, theirs, b, a_spheres, b_spheres)) {
        return bounding;
    }
    // place_spheres gives every sphere the path's radius at its start; what it has grown
    // since is added here.
    const double grown = (ra - a.radius) + (rb - b.radius);
    const SphereAt whole_a{Vec3{}, a.radius};
    const SphereAt whole_b{Vec3{}, b.radius};
    const std::size_t a_count = a_spheres.empty() ? 1 : a_spheres.size();
    const std::size_t b_count = b_spheres.empty() ? 1 : b_spheres.size();
    double least = infinity;
    for (std::size_t i = 0; i < a_count; ++i) {
        const SphereAt& sa = a_spheres.empty() ? whole_a : a_spheres[i];
        for (std::size_t j = 0; j < b_count; ++j) {
            const SphereAt& sb = b_spheres.empty() ? whole_b : b_spheres[j];
            const double gap = length((pa + sa.offset) - (pb + sb.offset)) -
                               (sa.radius + sb.radius) - grown;
            if (gap < least) {
                least = gap;
            }
        }
    }
    return least;
}

double closing_at_start(const Path& a, const Path& b) {
    const PathState sa = state_at(a, 0.0);
    const PathState sb = state_at(b, 0.0);
    const Vec3 r = sa.position - sb.position;
    const double distance = length(r);
    if (!(distance > 0.0)) {
        return 0.0;  // not called for coincident centres; a guard against the division
    }
    const double rate = -dot(r, sa.velocity - sb.velocity) / distance;
    return rate > 0.0 ? rate : 0.0;
}

// A guided agent that can still give way: not on station at the last committed tick. Taken
// from Memory, not from this tick's decisions, so that both parties of a pair agree.
bool can_dodge(const World& world, std::uint32_t agent) {
    return world.agents[agent].guided && !world.memory[agent].holding;
}

// The rest velocity new contingencies of this agent should end at.
Vec3 wanted_rest_velocity(const AgentView& me) {
    return me.target.status == Status::Valid ? me.target.rest_velocity : me.rest_velocity;
}

SideParty side_party(const World& world, std::uint32_t agent) {
    const AgentView& a = world.agents[agent];
    SideParty party;
    party.id = a.in->id;
    party.position = a.position;
    party.velocity = a.velocity;
    party.lateral_axis = world.memory[agent].lateral_axis;
    party.acceleration = a.guided ? a.planning.acceleration : 0.0;
    party.holding = a.guided && world.memory[agent].holding;
    return party;
}

// The side for `agent` against `other`, from the pair in canonical orientation.
Vec3 fresh_side(const World& world, std::uint32_t agent, BodyRef other) {
    const double min_miss = world.config->selection.side_min_miss;
    SideParty me = side_party(world, agent);
    if (other.kind != Entity::Agent) {
        const ContactView& c = world.contacts[other.index];
        SideParty contact;
        contact.id = c.in->id;
        contact.position = c.position;
        contact.velocity = c.velocity;
        return pair_side(me, contact, world.seed, min_miss);
    }
    SideParty them = side_party(world, other.index);
    const std::uint32_t group = world.agents[agent].group;
    if (group != npos && group == world.agents[other.index].group) {
        const Vec3 centroid = world.groups[group].centroid;
        me.has_group_offset = true;
        me.group_offset = me.position - centroid;
        them.has_group_offset = true;
        them.group_offset = them.position - centroid;
    }
    if (me.id < them.id) {
        return pair_side(me, them, world.seed, min_miss);
    }
    return -pair_side(them, me, world.seed, min_miss);
}

// --- Certainly clear -----------------------------------------------------------------------

// One of the deciding agent's own paths. Without bounds (null) every pair is swept.
struct Motion {
    const Path& path;
    const PathBounds* bounds = nullptr;
};

// Whether a sweep of `mine` against the other body's plan over [0, t_end] would certainly
// report the pair clear by `asked`, for every path within stray * t of `mine` (bounds.h).
// `other` is that plan and `bounds` where the World keeps the bounds of the agents' plans. The
// bounding spheres hold the proxies, so it covers compound bodies too.
bool surely_clear_of(const World& world, const Motion& mine, BodyRef body, const Path& other,
                     std::span<const PathBounds> bounds, double t_end, double asked,
                     double stray = 0.0) {
    if (mine.bounds == nullptr) {
        return false;
    }
    const double tolerance = world.config->safety.sweep_tolerance;
    const bool clear =
            body.kind == Entity::Agent
                    ? body.index < bounds.size() && surely_clear(*mine.bounds, bounds[body.index],
                                                                 t_end, asked, tolerance, stray)
                    : surely_clear(*mine.bounds, uniform_bounds(other), t_end, asked, tolerance,
                                   stray);
#ifdef FLIGHTWEAVE_VERIFY_BOUNDS
    if (clear && !sweep(mine.path, other, 0.0, t_end, asked, tolerance).clear) {
        std::abort();
    }
#endif
    return clear;
}

// --- One agent, one rest velocity ----------------------------------------------------------

// What every candidate of an agent toward one rest velocity starts from, and how far such a
// candidate can stray from the reference paths the culls sweep.
struct PassFrame {
    std::array<Vec3, max_latency_ticks> in_flight{};
    std::uint32_t latency = 0;
    Vec3 rest{};
    Vec3 start_velocity{};       // m/s, where the commit begins
    double hold_time = 0;        // s, T_hold of an ordinary candidate
    double acceleration = 0;     // m/s^2, bound on any ordinary candidate's acceleration
    double stray = 0;            // m, D of select.h
    double intent_stray = 0;     // m/s, U of select.h
    double rest_time = 0;        // s, bound on when a candidate's contingency is at rest
    bool cullable = false;
};

PlanStart plan_start(const World& world, std::uint32_t agent, const PassFrame& frame) {
    const AgentView& me = world.agents[agent];
    PlanStart start;
    start.position = me.position;
    start.velocity = me.velocity;
    start.in_flight = std::span<const Vec3>(frame.in_flight.data(), frame.latency);
    start.dt = world.dt;
    start.radius = me.radius;
    return start;
}

// Bound on the acceleration of any clamped candidate: the planning share of the larger of the
// two ability limits (braking may exceed acceleration).
double acceleration_bound(const AgentView& me, const Config& config) {
    const Ability& ability = me.in->ability;
    const double hard = config.safety.acceleration_fraction *
                        larger(ability.max_acceleration, ability.max_braking) *
                        me.planning.scale;
    return larger(hard, me.planning.acceleration) * bound_slack;
}

double ordinary_hold_time(const World& world, const AgentView& me) {
    return static_cast<double>(world.config->safety.order_grace_ticks) * world.dt +
           me.planning.response_delay;
}

PassFrame make_frame(const World& world, std::uint32_t agent, const Preference& preference,
                     Vec3 rest) {
    const AgentView& me = world.agents[agent];
    const Config& config = *world.config;
    PassFrame frame;
    frame.rest = rest;
    frame.latency = in_flight_orders(world, agent, frame.in_flight);
    frame.start_velocity = frame.latency == 0
                                   ? me.velocity
                                   : commit_start(plan_start(world, agent, frame)).velocity;
    frame.hold_time = ordinary_hold_time(world, me);
    frame.acceleration = acceleration_bound(me, config);

    const double dt = world.dt;
    const double a = frame.acceleration;
    const double b = me.planning.contingency_brake;
    const double s = length(frame.start_velocity - rest);
    const double commit_end = static_cast<double>(frame.latency + 1) * dt;
    frame.cullable = b > 0;
    if (frame.cullable) {
        // D. After a commit at up to `a` the velocity differs from the reference's by a dt
        // and the position by a dt^2 / 2; the difference is carried through the hold, and
        // through the brakes, where it cannot grow (two velocities each moving straight
        // toward the rest velocity at the same rate never move apart) and lasts at most the
        // longer brake, (s + a dt) / b. The last term covers the brake candidate, which is
        // the reference's own brake begun dt + T_hold earlier.
        frame.stray = (a * dt * (dt / 2 + frame.hold_time + (s + a * dt) / b) +
                       s * (dt + frame.hold_time)) *
                      bound_slack;
        frame.rest_time = commit_end + frame.hold_time + (s + a * dt) / b;
    } else {
        frame.rest_time = commit_end + frame.hold_time;
    }
    // U. An intent's velocity runs from the present one to the commit's end and on to the
    // intent velocity in straight lines, so it is never further from the present velocity
    // than the larger of those two; candidates are checked against this bound one by one.
    const Selection& selection = config.selection;
    frame.intent_stray = (larger(length(preference.velocity - frame.start_velocity),
                                 a * selection.intent_time) +
                          selection.nudge_fraction * a * selection.intent_time) *
                         bound_slack;
    return frame;
}

// Whether the bounds of `frame` hold for this candidate, i.e. whether a cull applies to it.
bool contingency_covered(const Candidate& c, double acceleration, double hold_time) {
    return c.index != candidate::hold && c.index != candidate::keep &&
           length(c.acceleration) <= acceleration && c.hold_time <= hold_time;
}

bool intent_covered(const Candidate& c, const PassFrame& frame, double dt) {
    if (c.index == candidate::hold || c.index == candidate::keep) {
        return false;
    }
    const double stray = larger(length(c.acceleration) * dt,
                                length(c.intent_velocity - frame.start_velocity));
    return stray <= frame.intent_stray;
}

// End of a contingency sweep against one body.
double contingency_end(const ActiveBody& body, const Path& mine, const Path& other) {
    if (body.invariant && body.horizon == infinity) {
        return larger(mine.rest_time, other.rest_time);
    }
    return body.horizon;
}

// How two parties divide an encounter between them, and how hard the pair can dodge.
struct PairStrength {
    double share = 1;     // 0..1, responsibility() of the deciding agent
    double weakest = 0;   // m/s^2, of the parties that can dodge, each weighted by its share
};

PairStrength pair_strength(const World& world, std::uint32_t agent, BodyRef other) {
    PairStrength pair;
    pair.share = responsibility(world, agent, other);
    pair.weakest = infinity;
    if (pair.share > 0 && can_dodge(world, agent)) {
        pair.weakest = smaller(pair.weakest,
                               world.agents[agent].planning.acceleration / pair.share);
    }
    if (other.kind == Entity::Agent && can_dodge(world, other.index)) {
        const double theirs = responsibility(world, other.index, BodyRef{Entity::Agent, agent});
        if (theirs > 0) {
            pair.weakest = smaller(pair.weakest,
                                   world.agents[other.index].planning.acceleration / theirs);
        }
    }
    return pair;
}

// pair_strength() of one agent against one body after another. All it reads of the other body
// is whether it can dodge, its acceleration and its priority, and the bodies of a swarm mostly
// have those in common: the last answer is given again as long as they do not change.
class PairStrengths {
public:
    const PairStrength& of(const World& world, std::uint32_t agent, BodyRef other) {
        double acceleration = 0;
        std::int64_t priority = 0;
        const bool dodges = other.kind == Entity::Agent && can_dodge(world, other.index);
        if (dodges) {
            acceleration = world.agents[other.index].planning.acceleration;
            priority = world.agents[other.index].in->priority;
        }
        if (!known_ || dodges != dodges_ || acceleration != acceleration_ ||
            priority != priority_) {
            pair_ = pair_strength(world, agent, other);
            known_ = true;
            dodges_ = dodges;
            acceleration_ = acceleration;
            priority_ = priority;
        }
        return pair_;
    }

private:
    PairStrength pair_{};
    double acceleration_ = 0;
    std::int64_t priority_ = 0;
    bool dodges_ = false;
    bool known_ = false;
};

double pair_anticipation(const Selection& selection, const PairStrength& pair,
                         double closing_speed) {
    const double closing = closing_speed > 0 ? closing_speed : 0.0;
    double tau = selection.anticipation_max;
    if (pair.weakest > 0) {
        tau = selection.anticipation_min +
              closing / (2.0 * selection.anticipation_brake_fraction * pair.weakest);
    }
    return smaller(tau, selection.anticipation_max);
}

// The acceleration that acted during the period that has just ended, as far as it was scheduled.
Vec3 acting(const AgentMemory& memory, Tick tick) {
    if (!memory.has_plan || tick <= memory.plan_tick ||
        tick - 1 - memory.plan_tick >= memory.schedule_count) {
        return {};
    }
    return memory.schedule[static_cast<std::size_t>(tick - 1 - memory.plan_tick)];
}

// m, on top of the required gap, that a new contingency of this agent is asked for with `body`.
// Never of `keep`: what was certified with it may use it up.
double asked_for_delay(const World& world, std::uint32_t agent, const Candidate& candidate,
                       const ActiveBody& body, const Path& contingency) {
    if (!body.has_dock || candidate.index == candidate::keep) {
        return 0.0;
    }
    const std::uint32_t other = body.body.index;
    return late_by(world, agent, contingency) +
           (body.body.kind == Entity::Agent ? late_by(world, other, world.contingency[other])
                                            : 0.0);
}

// Marks the pairs with a dock in them (ActiveBody::has_dock).
void mark_docks(const World& world, std::uint32_t agent, std::span<ActiveBody> bodies) {
    // Without a plan to keep, one that has just been let go say, nothing is gained by turning down
    // what keeps the required gap.
    if (!world.memory[agent].has_plan) {
        return;
    }
    const std::uint32_t mine = world.agents[agent].dock;
    const bool inside = mine != npos && in_corridor(world.dock_memory[mine]);
    for (ActiveBody& body : bodies) {
        body.has_dock = body.body.kind == Entity::Agent
                                ? mine != npos || world.agents[body.body.index].dock != npos
                                : inside;
    }
}

// Lists the bodies; no culls. See collect_bodies.
std::uint32_t list_bodies(const World& world, std::uint32_t agent, const PassFrame& frame,
                          AgentMemory& memory, std::span<ActiveBody> out,
                          std::uint32_t& evictions) {
    const AgentView& me = world.agents[agent];
    const Config& config = *world.config;
    const Selection& selection = config.selection;
    std::uint32_t count = 0;
    PairStrengths strengths;

    const auto add = [&](BodyRef ref) {
        if (count >= out.size()) {
            return;
        }
        ActiveBody& body = out[count];
        body = ActiveBody{};
        body.body = ref;
        const Kinematics other = kinematics(world, ref);
        body.required_gap = required_gap(world, agent, ref);
        body.stop_gap = body.required_gap;

        const Vec3 r = me.position - other.position;
        const Vec3 v = me.velocity - other.velocity;
        const double range = length(r);
        double closing = range > 0 ? -dot(r, v) / range : 0.0;
        if (!(closing > 0)) {
            closing = 0;
        }
        body.comfort_gap = body.required_gap + selection.comfort_margin +
                           selection.closing_time_margin * closing;
        const PairStrength& strength = strengths.of(world, agent, ref);
        body.share = strength.share;
        body.anticipation = pair_anticipation(selection, strength, closing);

        // Which check its contingency falls under.
        double other_rest_time = 0;
        if (ref.kind == Entity::Agent) {
            const AgentView& a = world.agents[ref.index];
            other_rest_time = world.contingency[ref.index].rest_time;
            body.invariant = a.guided && a.rest_velocity == frame.rest;
            // A holding agent leaves it to the cooperating agents that fly to go round it:
            // they see a ball riding its slot. That holds for the agents of its own frame,
            // whose stations do not move against its own, and for any agent that is not on
            // station itself. It does not hold for an agent that keeps station in a group
            // with another rest velocity: that one is carried along by its frame and goes
            // round nobody, so two such agents would each wait for the other to give way.
            body.intent_exempt = a.guided && (body.invariant || !world.memory[ref.index].holding);
            body.horizon = infinity;
        } else {
            const ContactView& c = world.contacts[ref.index];
            const Vec3 drift = c.velocity - frame.rest;
            body.invariant =
                    c.obstacle && length(drift) <= config.routing.static_speed_tolerance;
            // An obstacle that is exactly at rest in this frame is checked for ever. One that
            // merely drifts slower than the tolerance is still an invariant body, but only as
            // far as the prediction reaches.
            body.horizon = body.invariant && drift == Vec3{} ? infinity : 0.0;
        }
        if (!(body.invariant && body.horizon == infinity)) {
            body.horizon = smaller(config.safety.max_horizon,
                                   larger(frame.rest_time, other_rest_time) +
                                           config.safety.traffic_dwell);
        }

        // Passing side: latched while the straight-line encounter comes inside the comfort
        // gap within the anticipation time; an entry not yet released is still honoured.
        const double vv = dot(v, v);
        double t = vv > 0 ? -dot(r, v) / vv : 0.0;
        if (!(t > 0)) {
            t = 0;
        }
        t = smaller(t, body.anticipation);
        const double miss = length(r + v * t);
        // (The radii are summed first so that both parties compute the same number.)
        const bool live = miss - (me.radius + other.radius) < body.comfort_gap;
        const PassingSide* latched = find_side(memory, ref.kind, other.id);
        // Whoever makes room beside an owner goes round it to the place it was given, and does not
        // pass it: with the side it stood on held against it, it did not leave at all.
        const bool goes_round = me.give_way.room && ref.kind == Entity::Contact &&
                                length(other.velocity - frame.rest) <=
                                        config.routing.static_speed_tolerance;
        if (goes_round) {
            // no side
        } else if (live) {
            const Vec3 side = latched != nullptr ? latched->side : fresh_side(world, agent, ref);
            bool evicted = false;
            body.side = latch_side(memory, ref.kind, other.id, side, world.tick, evicted);
            body.has_side = true;
            if (evicted) {
                ++evictions;
            }
        } else if (latched != nullptr) {
            body.side = latched->side;
            body.has_side = true;
        }

        ++count;
    };

    for (std::uint32_t j = 0; j < world.agents.size(); ++j) {
        if (j != agent && world.agents[j].body) {
            add(BodyRef{Entity::Agent, j});
        }
    }
    for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
        add(BodyRef{Entity::Contact, c});
    }
    if (!world.docks.empty()) {
        mark_docks(world, agent, out.first(count));
    }
    return count;
}

// Marks the bodies no covered candidate can be affected by. See collect_bodies. A cull is a
// test against the bounds, not a sweep: it may keep a body that is out of reach, which costs a
// test per candidate and changes nothing. A World without bounds gets no culls.
void apply_culls(const World& world, std::uint32_t agent, const PassFrame& frame,
                 std::span<ActiveBody> bodies) {
    if (!frame.cullable || world.contingency_bounds.empty()) {
        return;
    }
    const AgentView& me = world.agents[agent];
    const double slack = cull_tolerances * world.config->safety.sweep_tolerance;
    const PlanStart start = plan_start(world, agent, frame);
    const Path reference = contingency_path(start, Vec3{}, frame.hold_time, frame.rest,
                                            me.planning.contingency_brake);
    const double ramp = me.planning.acceleration > 0 ? me.planning.acceleration : 1.0;
    const Path steady = intent_path(start, Vec3{}, frame.start_velocity, ramp);
    const PathBounds reference_bounds = path_bounds(reference);
    const PathBounds steady_bounds = path_bounds(steady);

    // The sweep takes the growth of an uncertain mover per piece, and pieces differ from
    // candidate to candidate: no bound covers that, so such bodies are always swept.
    Path storage;
    for (ActiveBody& body : bodies) {
        const Path& plan = contingency_of(world, body.body, storage);
        const double asked = body.invariant ? body.required_gap : body.stop_gap;
        body.check_contingency = body.has_dock || !surely_clear_of(
                world, {reference, &reference_bounds}, body.body, plan, world.contingency_bounds,
                contingency_end(body, reference, plan), asked + frame.stray + slack);
        // The velocities differ by U at most, so the positions by U t after t seconds.
        const Path& announced = intent_of(world, body.body, storage);
        body.check_intent = !surely_clear_of(
                world, {steady, &steady_bounds}, body.body, announced, world.intent_bounds,
                body.anticipation, body.comfort_gap + slack, frame.intent_stray);
    }
}

// --- Evaluation ----------------------------------------------------------------------------

// The two bodies the preferred manoeuvre meets first (failed check or inside comfort).
struct Limiters {
    std::array<std::uint32_t, 2> body{npos, npos};  // index into the body list
    std::array<double, 2> time{infinity, infinity};
    std::uint32_t count = 0;

    void add(std::uint32_t index, double when) {
        for (std::uint32_t k = 0; k < count; ++k) {
            if (body[k] == index) {
                if (when < time[k]) {
                    time[k] = when;
                    if (k == 1 && time[1] < time[0]) {
                        const std::uint32_t b = body[0];
                        const double t = time[0];
                        body[0] = body[1];
                        time[0] = time[1];
                        body[1] = b;
                        time[1] = t;
                    }
                }
                return;
            }
        }
        if (count < 2) {
            body[count] = index;
            time[count] = when;
            ++count;
        } else if (when < time[1]) {
            body[1] = index;
            time[1] = when;
        } else {
            return;
        }
        if (count == 2 && time[1] < time[0]) {
            const std::uint32_t b = body[0];
            const double t = time[0];
            body[0] = body[1];
            time[0] = time[1];
            body[1] = b;
            time[1] = t;
        }
    }
};

struct Running {
    Evaluation e{};
    bool invariant_failed = false;
    bool clean_stop_failed = false;
    bool intent_failed = false;
    double limiter_key = infinity;  // smallest (gap - required) among limiting bodies
    double comfort = 0;             // sum of the comfort terms, before the weight
    bool squeeze = false;           // no comfort terms against other agents (Preference)
};

void note_limiter(Running& run, const ActiveBody& body, const Clearance& c) {
    const double key = c.gap - body.required_gap;
    if (key < run.limiter_key) {
        run.limiter_key = key;
        run.e.limiter = body.body;
        run.e.closest_time = c.time;
        run.e.closest_gap = c.gap;
        run.e.required_gap = body.required_gap;
    }
}

// The pair of paths a check was made on.
struct Checked {
    const Shape& mine;
    const Path& path;
    const Shape& theirs;
    const Path& other;
    double end = 0;    // s, the end of the interval that was swept
    double asked = 0;  // m, the gap the sweep was asked to show
};

// A failed check. Beyond what the sweep reports, two things are read off the paths:
//
// A gap that is ALREADY below what was asked as the paths begin cannot be chosen away, and
// it is the same for every candidate. The sweep's smallest gap for a candidate that does
// not close in any further is that present gap, less the sweep's own error: up to two
// tolerances on a path that accelerates and nothing on one that stands still. Compared as
// reported, standing still was the "shallowest" violation of all by those few millimetres,
// and an agent inside the required gap of a body at rest coasted there for ever. So for such
// a pair the depth is taken as min(reported + 2 tolerances, gap now), as the comfort term
// does, and a candidate that does not go deeper than the present gap is charged the present
// gap exactly, with the closing speed of this instant.
//
// The gap at the END of the checked interval (both at rest, for check I) says where the
// manoeuvre leaves the pair. What is still missing there, min(0, gap at the end - required),
// decides among candidates that are equal on everything else: the one that ends further out
// is the one that opens the gap (select.h, better). A manoeuvre that ends with the required
// gap is not rewarded for ending with more: among those the lower index wins as before, so
// the way out is no faster than it has to be and a pair that is already flying apart is not
// driven apart harder.
void note_failure(const World& world, Running& run, const ActiveBody& body,
                  const Clearance& c, Check check, const Checked& on) {
    if (run.e.failed == Check::None) {
        run.e.failed = check;
    }
    if (c.violation_time < run.e.violation_time) {
        run.e.violation_time = c.violation_time;
    }
    double gap = c.gap;
    double closing = c.closing_speed;
    // Two bodies at one point have no direction that separates them: such a pair is left
    // as the sweep reports it and says nothing about where a manoeuvre ends (limitations,
    // "coincident centres").
    const bool apart = state_at(on.path, 0.0).position != state_at(on.other, 0.0).position;
    if (apart) {
        const double now = gap_at(world, on.mine, on.path, on.theirs, on.other, 0.0);
        if (now < on.asked) {
            gap = c.gap + 2.0 * world.config->safety.sweep_tolerance;
            if (!(gap < now)) {
                gap = now;
                closing = closing_at_start(on.path, on.other);
            }
        }
        const double missing =
                gap_at(world, on.mine, on.path, on.theirs, on.other, on.end) -
                body.required_gap;
        if (missing < run.e.end_gap) {
            run.e.end_gap = missing;  // end_gap starts at 0: only a shortfall counts
        }
    }
    const double margin = gap - body.required_gap;
    if (margin < run.e.violation_gap) {
        run.e.violation_gap = margin;
        run.e.closing_speed = closing;
    }
    note_limiter(run, body, c);
}

// Checks I and F. `best`, if given, is an evaluation this one has to beat: the function
// returns false as soon as it cannot (the evaluation is then incomplete and must be dropped;
// only `failed`, the check it was turned down by, is still read of it). `docks`: there may be
// pairs with a dock (ActiveBody::has_dock). This is the innermost loop of a step, so without any
// dock run_pass() takes the one that does not ask.
template <bool docks>
bool run_contingency(const World& world, [[maybe_unused]] std::uint32_t agent, const Shape& mine,
                     const Candidate& candidate, const Motion& motion,
                     std::span<const ActiveBody> bodies, bool covered, bool shortcut,
                     const Evaluation* best, Running& run, std::uint32_t& pair_checks,
                     Limiters* limiters) {
    const Path& contingency = motion.path;
    const double tolerance = world.config->safety.sweep_tolerance;
    const double certify = candidate.index == candidate::keep
                                   ? 0.0
                                   : certify_tolerances * tolerance + certify_epsilon;
    Path storage;

    // I first: nothing else matters if the invariant is lost.
    for (std::uint32_t k = 0; k < bodies.size(); ++k) {
        const ActiveBody& body = bodies[k];
        if (!body.invariant || (covered && !body.check_contingency)) {
            continue;
        }
        const Path& other = contingency_of(world, body.body, storage);
        const double end = contingency_end(body, contingency, other);
        double asked = body.required_gap + certify;
        if constexpr (docks) {
            asked += asked_for_delay(world, agent, candidate, body, contingency);
        }
        if (surely_clear_of(world, motion, body.body, other, world.contingency_bounds, end,
                            asked)) {
            continue;
        }
        const Shape theirs = shape_of(world, body.body);
        const Clearance c = pair_sweep(world, mine, contingency, theirs, other, end, asked,
                                       shortcut, pair_checks);
        // A pair that rests at the certified gap and moves apart loses nothing, but the sweep's
        // own error said it did, for every manoeuvre that begins there: two agents that had
        // stopped for one another within half a millimetre of that gap could then never move
        // again. The projection has no such error (sweep.h).
        if (c.clear || projected_gap(contingency, other, end) >= asked) {
            continue;
        }
        run.invariant_failed = true;
        note_failure(world, run, body, c, Check::Invariant,
                     Checked{mine, contingency, theirs, other, end, asked});
        if (limiters != nullptr) {
            limiters->add(k, c.violation_time);
        }
        if (best != nullptr && best->tier < tier::invariant_lost) {
            return false;
        }
    }
    if (run.invariant_failed) {
        return true;
    }

    for (std::uint32_t k = 0; k < bodies.size(); ++k) {
        const ActiveBody& body = bodies[k];
        if (body.invariant || (covered && !body.check_contingency)) {
            continue;
        }
        const Path& other = contingency_of(world, body.body, storage);
        const double end = contingency_end(body, contingency, other);
        double asked = body.stop_gap;
        if constexpr (docks) {
            asked += asked_for_delay(world, agent, candidate, body, contingency);
        }
        if (surely_clear_of(world, motion, body.body, other, world.contingency_bounds, end,
                            asked)) {
            continue;
        }
        const Shape theirs = shape_of(world, body.body);
        const Clearance c = pair_sweep(world, mine, contingency, theirs, other, end, asked,
                                       shortcut, pair_checks);
        if (c.clear) {
            continue;
        }
        run.clean_stop_failed = true;
        note_failure(world, run, body, c, Check::CleanStop,
                     Checked{mine, contingency, theirs, other, end, asked});
        if (limiters != nullptr) {
            limiters->add(k, c.violation_time);
        }
        if (best != nullptr && best->tier == tier::clear) {
            return false;
        }
    }
    return true;
}

// The stop that is the closer call. Check F prefers a manoeuvre whose brake-out stays clear
// of a non-cooperating body to one whose brake-out does not. In front of the track of a body
// that keeps moving, that preference alone turns against its purpose: while the preferred
// manoeuvre's brake-out would end on the track, the only "clean" stop left is the one that
// ends at the track's edge, and an agent that would have been across seconds ahead of the
// body stands at the bare required gap while it goes by, on nothing but the prediction of
// its track.
//
// So, when the preferred manoeuvre keeps the required gap in flight (check N) and has no
// clean stop from such a body, its INTENT is swept against the body's announced motion over
// the horizon of check F. If flying on keeps a gap G over that time, a stop only counts as
// clean from that body if it keeps min(G, comfort gap) too: a stop that comes closer to the
// body than the flight it replaces is no better a stop than none, and the two are then
// ranked by what they cost. Nothing else changes:
//   - check I is untouched, so nothing a cooperating agent was promised is traded;
//   - a body that ends at rest relative to this agent's rest velocity (an obstacle, a hovering
//     contact) is left alone: a stop short of it is clear of it for good, whatever its gap;
//   - a stop that keeps its distance is still tier 0 and still wins;
//   - where flying on is itself predicted to lose the required gap inside the horizon, the
//     stop is judged at the required gap as before, and giving way stays the clean choice.
//
// Called after the preferred manoeuvre has been predicted and before any other candidate or
// cull, with the preferred manoeuvre's paths.
void raise_stop_gaps(const World& world, const Shape& mine, const Path& contingency,
                     const Path& intent, std::span<ActiveBody> bodies, bool shortcut,
                     std::uint32_t& pair_checks) {
    const double tolerance = world.config->safety.sweep_tolerance;
    Path plan_storage;
    Path intent_storage;
    for (ActiveBody& body : bodies) {
        if (body.invariant || !(body.comfort_gap > body.required_gap)) {
            continue;
        }
        const Path& plan = contingency_of(world, body.body, plan_storage);
        const double settled = contingency.rest_time > plan.rest_time ? contingency.rest_time
                                                                      : plan.rest_time;
        if (state_at(plan, settled).velocity == state_at(contingency, settled).velocity) {
            continue;
        }
        const Shape theirs = shape_of(world, body.body);
        const double end = contingency_end(body, contingency, plan);
        const Clearance stop = pair_sweep(world, mine, contingency, theirs, plan, end,
                                          body.required_gap, shortcut, pair_checks);
        if (stop.clear) {
            continue;
        }
        const Path& announced = intent_of(world, body.body, intent_storage);
        const Clearance flight = pair_sweep(world, mine, intent, theirs, announced, end,
                                            body.comfort_gap, shortcut, pair_checks);
        // A sweep that is not clear reports the minimum to within two tolerances; two more
        // keep a stop that is exactly as far away as the flight from failing on that error.
        double gap = flight.clear ? body.comfort_gap : flight.gap - 4.0 * tolerance;
        if (gap > body.comfort_gap) {
            gap = body.comfort_gap;
        }
        if (gap > body.stop_gap) {
            body.stop_gap = gap;
        }
    }
}

// Check N, the comfort terms and the passing sides. Same convention for `best`.
bool run_intent(const World& world, const Shape& mine, const Candidate& candidate,
                const Motion& motion, std::span<const ActiveBody> bodies, bool covered,
                double covered_until, bool shortcut, const Evaluation* best, Running& run,
                std::uint32_t& pair_checks, Limiters* limiters) {
    const Path& intent = motion.path;
    const Selection& selection = world.config->selection;
    const double tolerance = world.config->safety.sweep_tolerance;
    const bool holding = candidate.index == candidate::hold;
    const bool must_beat_clear =
            best != nullptr && best->tier == tier::clear && !best->wrong_side;
    Path storage;

    for (std::uint32_t k = 0; k < bodies.size(); ++k) {
        const ActiveBody& body = bodies[k];
        // A cull was made on the intent without its stop; it covers this candidate for a
        // body whose anticipation ends before the stop's brake begins.
        if ((holding && body.intent_exempt) ||
            (covered && !body.check_intent && body.anticipation <= covered_until)) {
            continue;
        }
        const Path& other = intent_of(world, body.body, storage);
        if (surely_clear_of(world, motion, body.body, other, world.intent_bounds,
                            body.anticipation, body.comfort_gap)) {
            continue;
        }
        const Shape theirs = shape_of(world, body.body);
        // Refined against the comfort gap, the larger of the two thresholds.
        const Clearance c = pair_sweep(world, mine, intent, theirs, other, body.anticipation,
                                       body.comfort_gap, shortcut, pair_checks);
        if (!(c.gap < body.comfort_gap)) {
            continue;
        }

        if (c.gap < body.required_gap) {
            // Predicted loss of the required gap.
            const std::uint8_t at_best =
                    run.clean_stop_failed ? tier::conflict : tier::correct_later;
            if (best != nullptr && best->tier < at_best) {
                if (run.e.failed == Check::None) {
                    run.e.failed = Check::Intent;
                }
                return false;
            }
            // A second sweep finds when it begins.
            const Clearance loss = pair_sweep(world, mine, intent, theirs, other,
                                              body.anticipation, body.required_gap, shortcut,
                                              pair_checks);
            Clearance report = c;
            report.violation_time = loss.clear ? c.time : loss.violation_time;
            run.intent_failed = true;
            note_failure(world, run, body, report, Check::Intent,
                         Checked{mine, intent, theirs, other, body.anticipation,
                                 body.required_gap});
        } else {
            note_limiter(run, body, c);
        }
        if (limiters != nullptr) {
            limiters->add(k, c.time);
        }

        // Comfort: this agent's share of the gap that would go missing, discounted with
        // time. Only what the candidate loses on the gap the pair has now is charged. The
        // present gap is the same for every candidate; charging it, undiscounted, to the
        // candidates that open it at once (closest approach: now) and discounted to those that
        // close further (closest approach: later) made closing in the cheaper thing to do.
        double margin = selection.comfort_margin;
        if (!(margin > 0)) {
            margin = body.comfort_gap - body.required_gap;
        }
        const bool charged = !(run.squeeze && body.body.kind == Entity::Agent);
        if (margin > 0 && charged) {
            const double now = present_gap(world, mine, intent, theirs, other);
            // A sweep may report up to two tolerances less than the true minimum.
            double least = c.gap + 2.0 * tolerance;
            if (least > now) {
                least = now;
            }
            const double missing = (body.comfort_gap - least) / margin;
            const double already = now < body.comfort_gap ? (body.comfort_gap - now) / margin : 0.0;
            if (missing > already) {
                run.comfort += 2.0 * body.share * (missing * missing - already * already) /
                               (1.0 + c.time / 2.0);
            }
        }

        // Side: where is this agent, seen from the other, when they are closest?
        if (body.has_side && !run.e.wrong_side) {
            const Vec3 miss =
                    state_at(intent, c.time).position - state_at(other, c.time).position;
            if (dot(miss, body.side) < -1e-9 * length(miss)) {
                run.e.wrong_side = true;
            }
        }

        if (must_beat_clear) {
            if (run.e.wrong_side) {
                return false;
            }
            const double cost = candidate.base_cost + selection.weight_comfort * run.comfort;
            if (compare_cost(cost, best->cost) > 0) {
                return false;
            }
        }
    }
    return true;
}

Evaluation finish(const World& world, const Candidate& candidate, Running& run) {
    if (run.invariant_failed) {
        run.e.tier = tier::invariant_lost;
    } else if (run.clean_stop_failed) {
        run.e.tier = run.intent_failed ? tier::conflict : tier::no_clean_stop;
    } else {
        run.e.tier = run.intent_failed ? tier::correct_later : tier::clear;
    }
    run.e.cost = candidate.base_cost + world.config->selection.weight_comfort * run.comfort;
    return run.e;
}

// --- Selection -----------------------------------------------------------------------------

// The best candidate toward one rest velocity.
struct Outcome {
    bool found = false;
    bool allowed_for_delay = false;  // a pair with a dock was among the bodies
    Candidate chosen{};
    Evaluation evaluation{};
    Evaluation preferred{};
    Path contingency{};
    Path intent{};
};

double hold_allowance_of(const World& world, const AgentView& me) {
    const ArrivalPolicy policy =
            me.group != npos ? world.groups[me.group].in->arrival : ArrivalPolicy{};
    return world.config->safety.hold_allowance_factor * policy.position_tolerance;
}

// `prompt`: new plans are asked for the required gap alone, as if no pilot were late (late_by).
void run_pass(const World& world, std::uint32_t agent, const Preference& preference,
              AgentMemory& memory, std::span<ActiveBody> scratch, bool cull, Vec3 rest,
              const Path& kept_contingency, bool prompt, Decision& stats, Outcome& out) {
    const AgentView& me = world.agents[agent];
    const double dt = world.dt;
    const PassFrame frame = make_frame(world, agent, preference, rest);
    const PlanStart start = plan_start(world, agent, frame);
    const double brake = me.planning.contingency_brake;
    const double ramp = me.planning.acceleration > 0 ? me.planning.acceleration : 1.0;
    const IntentStop stop = intent_stop(me);

    std::array<Candidate, max_candidates> candidates;
    std::uint32_t generated = generate_candidates(world, agent, preference, rest, {}, candidates);
    // `keep` brakes to the remembered rest velocity whatever this pass is for. The body list
    // of a pass is sorted into checks I and F for ITS rest velocity, so keep is only judged
    // in the pass whose rest velocity it shares (step 4 runs that pass whenever it matters).
    if (candidates[candidate::keep].valid &&
        !(candidates[candidate::keep].rest_velocity == rest)) {
        candidates[candidate::keep].valid = false;
        --generated;
    }

    std::uint32_t evictions = 0;
    const std::uint32_t body_count = list_bodies(world, agent, frame, memory, scratch, evictions);
    stats.side_evictions += evictions;
    const std::span<ActiveBody> bodies = scratch.first(body_count);
    if (!world.docks.empty()) {
        for (ActiveBody& body : bodies) {
            out.allowed_for_delay = out.allowed_for_delay || body.has_dock;
            body.has_dock = body.has_dock && !prompt;
        }
    }
    bool culled = false;

    const Shape mine = shape_of(world, BodyRef{Entity::Agent, agent});
    Path contingency;
    Path intent;
    // Without the culls every pair is swept: that is what the tests compare with.
    const bool bounded = cull && !world.contingency_bounds.empty();
    PathBounds bounds;
    const auto motion = [&](const Path& path) {
        if (bounded) {
            bounds = path_bounds(path);
        }
        return Motion{path, bounded ? &bounds : nullptr};
    };
    // Builds the candidate's paths and predicts it. False: it cannot beat `best`.
    const auto predict = [&](const Candidate& c, const Evaluation* best, Limiters* limiters,
                             Evaluation& result) {
        const bool cover_contingency =
                culled && contingency_covered(c, frame.acceleration, frame.hold_time);
        const bool cover_intent = culled && intent_covered(c, frame, dt);
        if (c.index == candidate::hold) {
            const double until_brake = static_cast<double>(frame.latency + 1) * dt + c.hold_time;
            contingency = hold_path(me, hold_allowance_of(world, me), until_brake,
                                    c.rest_velocity, brake);
        } else if (c.index == candidate::keep) {
            contingency = kept_contingency;
        } else {
            contingency = contingency_path(start, c.acceleration, c.hold_time, c.rest_velocity,
                                           brake);
        }
        Running run;
        run.squeeze = preference.squeeze;
        ++stats.evaluated;
        bool complete =
                world.docks.empty()
                        ? run_contingency<false>(world, agent, mine, c, motion(contingency), bodies,
                                                 cover_contingency, cull, best, run,
                                                 stats.pair_checks, limiters)
                        : run_contingency<true>(world, agent, mine, c, motion(contingency), bodies,
                                                cover_contingency, cull, best, run,
                                                stats.pair_checks, limiters);
        if (complete) {
            // The intent is only built for a candidate that is still in the running. It is
            // needed even after a lost invariant: a tier 4 choice publishes it too.
            double covered_until = infinity;
            if (c.index == candidate::hold) {
                intent = contingency;
            } else {
                intent = intent_path(start, c.acceleration, c.intent_velocity, ramp, stop,
                                     &covered_until);
            }
            if (!run.invariant_failed) {
                complete = run_intent(world, mine, c, motion(intent), bodies, cover_intent,
                                      covered_until, cull, best, run, stats.pair_checks,
                                      limiters);
            }
        }
        result = finish(world, c, run);
        switch (result.failed) {
            case Check::Invariant: ++stats.rejected_invariant; break;
            case Check::CleanStop: ++stats.rejected_clean_stop; break;
            case Check::Intent: ++stats.rejected_intent; break;
            case Check::None: break;
        }
        return complete;
    };

    const auto take = [&](const Candidate& c, const Evaluation& e) {
        out.found = true;
        out.chosen = c;
        out.evaluation = e;
        out.contingency = contingency;
        out.intent = intent;
    };

    // The preferred manoeuvre first, in full: it is reported, and what limits it says which
    // way the tangent candidates should go.
    Limiters limiters;
    {
        Evaluation e;
        predict(candidates[candidate::preferred], nullptr, &limiters, e);
        out.preferred = e;
        take(candidates[candidate::preferred], e);
        if (e.tier == tier::no_clean_stop) {
            // It keeps its distance in flight (check N) but not in a stop: is a stop the
            // closer call?
            raise_stop_gaps(world, mine, contingency, intent, bodies, cull, stats.pair_checks);
        }
    }

    if (limiters.count > 0) {
        std::array<TangentLimiter, 2> round{};
        Path storage;
        for (std::uint32_t k = 0; k < limiters.count; ++k) {
            const ActiveBody& body = bodies[limiters.body[k]];
            const Kinematics other = kinematics(world, body.body);
            const Path& announced = intent_of(world, body.body, storage);
            const double when = limiters.time[k] < body.anticipation ? limiters.time[k]
                                                                       : body.anticipation;
            round[k].position = other.position;
            // What the other body means to be doing when the two meet. (Not the velocity its
            // intent ends with: an intent that stops for its target ends at rest.)
            round[k].velocity = state_at(announced, when).velocity;
            // Pass at the required gap plus this agent's share of the comfort margin.
            round[k].distance = me.radius + radius_at(announced, when) + body.required_gap +
                                body.share * (body.comfort_gap - body.required_gap);
            round[k].side = body.has_side ? body.side : fresh_side(world, agent, body.body);
        }
        generated += add_tangent_candidates(
                world, agent, preference, rest,
                std::span<const TangentLimiter>(round.data(), limiters.count), candidates);
    }
    stats.generated = static_cast<std::uint16_t>(stats.generated + generated);

    // The tangent candidates next: they are aimed at exactly what limits the preferred
    // manoeuvre, so they are the likeliest to give a clear result that lets most of the
    // others be skipped or abandoned early. Then the rest in ascending (base cost, index).
    // The order only decides how much work is done, not who wins.
    std::array<std::uint8_t, max_candidates> order{};
    std::uint32_t order_count = 0;
    std::uint32_t unsorted = 0;
    for (std::uint8_t k = candidate::tangent; k < candidate::nudge; ++k) {
        if (candidates[k].valid) {
            order[order_count] = k;
            ++order_count;
        }
    }
    unsorted = order_count;
    for (std::uint8_t k = 0; k < candidate::count; ++k) {
        if (!candidates[k].valid || k == candidate::preferred ||
            (k >= candidate::tangent && k < candidate::nudge)) {
            continue;
        }
        std::uint32_t at = order_count;
        while (at > unsorted && candidates[order[at - 1]].base_cost > candidates[k].base_cost) {
            order[at] = order[at - 1];
            --at;
        }
        order[at] = k;
        ++order_count;
    }

    for (std::uint32_t n = 0; n < order_count; ++n) {
        const Candidate& c = candidates[order[n]];
        if (out.evaluation.tier == tier::clear && !out.evaluation.wrong_side) {
            // A cost is never below its base cost. Once the best is clear and on the right
            // side, a candidate whose base cost is already higher cannot win, nor can any
            // after it; one whose base cost merely ties can only win on a lower index.
            const int order_to_best = compare_cost(c.base_cost, out.evaluation.cost);
            if (order_to_best > 0) {
                if (n >= unsorted) {
                    break;
                }
                continue;
            }
            if (order_to_best == 0 && c.index > out.chosen.index) {
                continue;
            }
        }
        if (cull && !culled) {
            // A second candidate is needed after all: now the culls pay for themselves.
            apply_culls(world, agent, frame, bodies);
            culled = true;
        }
        Evaluation e;
        const Evaluation best = out.evaluation;
        if (predict(c, &best, nullptr, e) && better(e, c.index, best, out.chosen.index)) {
            take(c, e);
        }
    }
}

std::uint64_t release_ticks(double seconds, double dt) {
    if (!(seconds > 0) || !(dt > 0)) {
        return 0;
    }
    const double ratio = seconds / dt;
    if (!(ratio < 1e15)) {
        return ~std::uint64_t{0};
    }
    std::uint64_t ticks = static_cast<std::uint64_t>(ratio);
    if (static_cast<double>(ticks) * dt < seconds) {
        ++ticks;
    }
    return ticks;
}

}  // namespace

double late_by(const World& world, std::uint32_t agent, const Path& path) {
    const AgentView& me = world.agents[agent];
    const double astray = me.dock != npos ? world.docks[me.dock].astray : 0.0;
    const double delay = me.guided ? me.planning.response_delay : 0.0;
    if (!(delay > 0)) {
        return astray;
    }
    const Vec3 now = acting(world.memory[agent], world.tick);
    double most = 0;
    Vec3 lag{};
    for (std::uint32_t k = 0; k < path.count; ++k) {
        lag = lag + (now - path.segments[k].acceleration) * path.segments[k].duration;
        most = larger(most, length(lag));
    }
    return astray + most * delay;
}

double required_gap(const World& world, std::uint32_t agent, BodyRef other) {
    const Safety& safety = world.config->safety;
    double gap = safety.min_surface_gap;
    if (other.kind == Entity::Contact) {
        gap += world.contacts[other.index].margin;
    }
    if (world.agents[agent].guided) {
        gap += safety.tracking_tolerance;
    }
    if (other.kind == Entity::Agent && world.agents[other.index].guided) {
        gap += safety.tracking_tolerance;
    }
    return gap;
}

double responsibility(const World& world, std::uint32_t agent, BodyRef other) {
    if (other.kind != Entity::Agent || !can_dodge(world, other.index)) {
        return 1.0;
    }
    const AgentView& me = world.agents[agent];
    const AgentView& them = world.agents[other.index];
    double mine = me.planning.acceleration;
    double theirs = them.planning.acceleration;
    // Each step of priority above the other divides one's weight by priority_ratio.
    std::int64_t steps = static_cast<std::int64_t>(me.in->priority) -
                         static_cast<std::int64_t>(them.in->priority);
    if (steps > max_priority_steps) {
        steps = max_priority_steps;
    }
    if (steps < -max_priority_steps) {
        steps = -max_priority_steps;
    }
    const double ratio = world.config->selection.priority_ratio;
    for (; steps > 0; --steps) {
        mine = mine / ratio;
    }
    for (; steps < 0; ++steps) {
        theirs = theirs / ratio;
    }
    const double sum = mine + theirs;
    return sum > 0 ? mine / sum : 0.5;
}

double anticipation_time(const World& world, std::uint32_t agent, BodyRef other,
                         double closing_speed) {
    return pair_anticipation(world.config->selection, pair_strength(world, agent, other),
                             closing_speed);
}

std::uint32_t collect_bodies(const World& world, std::uint32_t agent,
                             const Preference& preference, AgentMemory& memory,
                             std::span<ActiveBody> out, std::uint32_t& evictions, bool cull) {
    const Vec3 rest = wanted_rest_velocity(world.agents[agent]);
    const PassFrame frame = make_frame(world, agent, preference, rest);
    const std::uint32_t count = list_bodies(world, agent, frame, memory, out, evictions);
    if (cull) {
        apply_culls(world, agent, frame, out.first(count));
    }
    return count;
}

Evaluation evaluate(const World& world, std::uint32_t agent, const Candidate& candidate,
                    const Path& contingency, const Path& intent,
                    std::span<const ActiveBody> bodies, std::uint32_t& pair_checks) {
    // A contingency cull is honoured for the candidates its bound covers (the list must have
    // been collected for the candidate's rest velocity). The intent bound depends on the
    // preference, which is not known here, so every body is swept for check N; that changes
    // nothing but the count, since a cull never changes a result.
    const AgentView& me = world.agents[agent];
    const bool covered = contingency_covered(candidate, acceleration_bound(me, *world.config),
                                             ordinary_hold_time(world, me));
    const Shape mine = shape_of(world, BodyRef{Entity::Agent, agent});
    Running run;
    // With the allowance: a release is asked for it where nobody has a dock yet.
    run_contingency<true>(world, agent, mine, candidate, Motion{contingency}, bodies, covered, true,
                          nullptr, run, pair_checks, nullptr);
    if (!run.invariant_failed) {
        run_intent(world, mine, candidate, Motion{intent}, bodies, false, infinity, true, nullptr,
                   run, pair_checks, nullptr);
    }
    return finish(world, candidate, run);
}

bool better(const Evaluation& a, std::uint8_t ia, const Evaluation& b, std::uint8_t ib) {
    if (a.tier != b.tier) {
        return a.tier < b.tier;
    }
    if (a.tier <= tier::correct_later) {
        if (a.wrong_side != b.wrong_side) {
            return !a.wrong_side;
        }
        const int order = compare_cost(a.cost, b.cost);
        if (order != 0) {
            return order < 0;
        }
    } else {
        if (a.violation_gap != b.violation_gap) {
            return a.violation_gap > b.violation_gap;
        }
        if (a.violation_time != b.violation_time) {
            return a.violation_time > b.violation_time;
        }
        if (a.closing_speed != b.closing_speed) {
            return a.closing_speed < b.closing_speed;
        }
        if (a.end_gap != b.end_gap) {
            return a.end_gap > b.end_gap;
        }
    }
    return ia < ib;
}

Decision select(const World& world, std::uint32_t agent, const Preference& preference,
                AgentMemory& memory, std::span<ActiveBody> scratch, bool cull) {
    Decision decision;
    AgentView& me = world.agents[agent];

    // The remainder of the last plan, before anything is overwritten: it is what `keep`
    // stands for. (Its intent is built like any other candidate's, from what it flies.)
    const Path kept_contingency = world.contingency[agent];

    release_sides(memory, world.tick,
                  release_ticks(world.config->selection.side_release_time, world.dt));

    const Vec3 wanted = wanted_rest_velocity(me);
    const Vec3 remembered = me.rest_velocity;

    Outcome outcome;
    run_pass(world, agent, preference, memory, scratch, cull, wanted, kept_contingency, false,
             decision, outcome);

    // Rest-velocity transition: the old certified contingency stays until a brake-out to the
    // new rest velocity is clear. "Not clear" is every tier in which check I or F failed:
    // 3 and 4, and also 1, where the new brake-out is not clear either and only the intent
    // is. (Tier 1 still wins the comparison below unless the old rest velocity offers a
    // clear candidate.)
    const bool brake_out_clear = outcome.evaluation.tier == tier::clear ||
                                 outcome.evaluation.tier == tier::correct_later;
    if (!brake_out_clear && !(remembered == wanted)) {
        Outcome old;
        run_pass(world, agent, preference, memory, scratch, cull, remembered, kept_contingency,
                 false, decision, old);
        if (old.found &&
            better(old.evaluation, old.chosen.index, outcome.evaluation, outcome.chosen.index)) {
            outcome = old;
            decision.kept_rest_velocity = true;
        }
    }

    // Beside a corridor new plans are asked for more than the required gap, so that `keep` can take
    // the place of one that a late pilot spoils. When the best there is leads into somebody all the
    // same, that room is not worth it: a body that comes would find the agent standing there,
    // because of what a pilot may do. Only a plan that is no conflict is taken for it.
    if (outcome.evaluation.tier >= tier::conflict && outcome.allowed_for_delay) {
        for (const bool kept : {false, true}) {
            if (kept && remembered == wanted) {
                break;
            }
            Outcome prompt;
            run_pass(world, agent, preference, memory, scratch, cull, kept ? remembered : wanted,
                     kept_contingency, true, decision, prompt);
            if (prompt.found && prompt.evaluation.tier < tier::conflict &&
                better(prompt.evaluation, prompt.chosen.index, outcome.evaluation,
                       outcome.chosen.index)) {
                prompt.preferred = outcome.preferred;
                outcome = prompt;
                decision.kept_rest_velocity = kept;
            }
        }
    }

    // What the library believes of the thrust (Memory::authority_scale) is a guess: an order that
    // never arrived looks like thrust that is missing, and a few of them leave a quarter. To plan
    // gently with that is right, to run into somebody with the brakes a quarter on is not. So when
    // everything is a conflict, ask for what the host says the body has; a pilot that really has
    // less gives what it has. Only with sockets: without them nothing changes from release A.
    if (outcome.evaluation.tier >= tier::conflict && !world.sockets.empty()) {
        const Planning believed = me.planning;
        const double age = world.snapshot != nullptr ? world.snapshot->clock.snapshot_age : 0.0;
        const Planning declared = planning_limits(*me.in, AgentMemory{}, *world.config, world.dt,
                                                  age, me.velocity - me.rest_velocity);
        bool taken = false;
        if (declared.scale > believed.scale) {
            me.planning = declared;
            for (const bool kept : {false, true}) {
                if (kept && remembered == wanted) {
                    break;
                }
                Outcome hard;
                run_pass(world, agent, preference, memory, scratch, cull,
                         kept ? remembered : wanted, kept_contingency, true, decision, hard);
                if (hard.found && better(hard.evaluation, hard.chosen.index, outcome.evaluation,
                                         outcome.chosen.index)) {
                    hard.preferred = outcome.preferred;
                    outcome = hard;
                    decision.kept_rest_velocity = kept;
                    taken = true;
                }
            }
        }
        if (!taken) {
            me.planning = believed;
        }
    }

    decision.chosen = outcome.chosen;
    decision.evaluation = outcome.evaluation;
    decision.preferred = outcome.preferred;

    world.contingency[agent] = outcome.contingency;
    world.intent[agent] = outcome.intent;
    if (!world.contingency_bounds.empty()) {
        world.contingency_bounds[agent] = path_bounds(outcome.contingency);
        world.intent_bounds[agent] = path_bounds(outcome.intent);
    }
    world.decided[agent] = 1;
    me.rest_velocity = outcome.chosen.rest_velocity;
    return decision;
}

}  // namespace flightweave::detail
