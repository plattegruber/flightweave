// Everything the library carries from one tick to the next.
//
// Memory is a plain value. Start with Memory{}, pass the one step() filled last time as
// `previous`, and a second one as `next`. It is trivially copyable: saving, replaying and
// rolling back are plain copies, and no pointer into a snapshot or workspace is ever kept.
//
//   Reset      assign Memory{}. Every agent then counts as newly appeared, all latches are
//              cleared, and the first tick has no certified plan to fall back on, so it may
//              honestly report UnavoidableConflict for a start that is already too close.
//   Restore    copy a saved value back. Same build + same inputs afterwards = identical
//              orders and identical Memory, bit for bit. Across compilers or CPUs results
//              agree to tolerance only.
//   Versions   Memory::version must equal memory_version; anything else is rejected
//              (Problem::MemoryVersionMismatch). Old saves are not migrated in this release.
//   Rejection  a rejected tick assigns `next = previous`.
//   Rebasing   Memory holds a few positions and velocities in the reference frame. When
//              the host moves the origin or changes the frame velocity it must call rebase(),
//              which transforms them together; step() rejects a frame_revision mismatch.
//   Size       sizeof(Memory) is about 1.4 kB per agent of capacity (372 kB at the default
//              256). Keep it off small stacks.
//
// The fields are documented for trace tools and tests. Treat them as read-only; their layout
// and meaning change with memory_version.
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "flightweave/config.h"
#include "flightweave/math.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave {

// A latched passing preference against one other body.
struct PassingSide {
    Entity kind = Entity::None;  // Agent or Contact; None: unused entry
    Id other = no_id;
    Vec3 side{};           // unit, reference axes: pass with this agent displaced along +side
    Tick last_needed = 0;  // last tick the encounter was live; released some time after
    bool flipped = false;  // reversed once by the stall ladder

    constexpr bool operator==(const PassingSide&) const = default;
};

struct AgentMemory {
    Id id = no_id;
    Id group = no_id;                  // membership at the last committed tick
    std::uint32_t group_revision = 0;  // Group::revision seen then
    bool guided = false;               // received an order other than None

    // --- The committed plan: the certified contingency of the last order. From plan_tick the
    // body follows `schedule` (one acceleration per coordination period: orders still in
    // flight because of latency, then the last order's own), holds the velocity reached until
    // brake_tick, plus the schedule_count - 1 ticks the order takes to reach the pilot, plus
    // response_delay, then nulls its velocity relative to rest_velocity at fallback_brake.
    // The remainder of this plan is always a legal choice on the next tick.
    bool has_plan = false;
    OrderKind order = OrderKind::None;
    Tick plan_tick = 0;
    Tick brake_tick = 0;               // == Guidance::valid_until_tick, counted from receipt
    std::uint8_t schedule_count = 0;   // 1 + latency ticks
    std::array<Vec3, max_latency_ticks + 1> schedule{};  // m/s^2, in order of taking effect
    Vec3 rest_velocity{};              // m/s
    double fallback_brake = 0;         // m/s^2
    double response_delay = 0;         // s
    double hold_allowance = 0;         // m, added to the proxy radius while holding
    Vec3 planned_position{};           // m, body origin expected at plan_tick + 1
    Vec3 planned_velocity{};           // m/s, likewise
    Vec3 intent_velocity{};            // m/s, the intent announced to neighbours
    std::uint8_t candidate_index = 0;  // which candidate was chosen
    bool coasting = false;             // inside the coast deadband (hysteresis)

    // --- Style.
    Vec3 lateral_axis{};  // persistent unit vector: seeded, then carried along the heading

    // --- Target and route.
    bool has_virtual_slot = false;  // a member without a slot keeps the offset it joined with
    // The straight line to its berth was closed by taken berths at the last tick (the
    // hysteresis of that test, and nothing else).
    bool berth_blocked = false;
    // 1 + the frame axis (+x -x +y -y +z -z) its berth was to be approached along at the
    // last tick, 0 for none: the route keeps to it (berth.h).
    std::uint8_t berth_direction = 0;
    Vec3 virtual_slot{};            // m, frame axes
    std::uint32_t waypoint_index = 0;  // next waypoint of the group's route; only increases
    // m, how much longer its way round taken berths was than the straight line to its berth
    // at the last tick; 0 when it was flown straight at it. The stall ladder adds it to what
    // is left to fly. Only ever compared against metres, so single precision is enough.
    float berth_extra = 0;
    double leg_length = 0;             // m, longest distance to the target seen on this leg
    Id detour_obstacle = no_id;        // contact being routed round
    Vec3 detour_normal{};              // unit normal of the detour plane; sets the side

    // --- Progress.
    double best_remaining = infinity;  // m, least it has had left to fly to its target on this leg
    Tick progress_tick = 0;            // when best_remaining last improved
    std::uint8_t stall_stage = 0;      // 0 none, 1 waiting, 2 sidestep, 3 flipped, 4 blocked
    bool has_flipped = false;
    // m, what it had left to fly at the last tick; infinity: not measured then. Only ever
    // compared with the next tick's value to notice a target that was moved (progress.h),
    // against a bound of centimetres or more, so single precision is enough.
    float last_remaining = std::numeric_limits<float>::infinity();
    Tick flip_tick = 0;
    Entity limiter_kind = Entity::None;  // what limited the last choice
    Id limiter_id = no_id;
    // The last stand-off this agent backed out of since it last held or was given another
    // target: the stalled agent it made room for, and when it began to (progress.h,
    // update_stand_off).
    Id stand_off_id = no_id;
    Tick stand_off_tick = 0;
    // m, x, y and z of the vector from its guided point to its target at the last tick;
    // infinity: not measured then. Where that vector should have got to by flying and where it
    // is tell a target that was put somewhere else (progress.h). A difference of positions, so
    // rebase() leaves it alone; compared against half a metre, so single precision is enough.
    std::array<float, 3> last_to_target{std::numeric_limits<float>::infinity(),
                                        std::numeric_limits<float>::infinity(),
                                        std::numeric_limits<float>::infinity()};
    // Release B: led out of the way of a docking (Reason::MakingRoom), to a place that far from its
    // station. Kept, so that it does not change with every bit of noise.
    Id room_owner = no_id;    // the owner of the docking; no_id: it is not led anywhere
    bool room_turns = false;  // its station turns with that owner
    Vec3 room_offset{};       // m; in the owner's axes if it turns, else reference axes

    // --- Arrival.
    bool holding = false;  // on station under a Hold order
    bool inside = false;   // inside the arrival tolerances at the last tick
    bool arrived = false;  // stayed inside for ArrivalPolicy::hold_time
    Tick hold_since = 0;   // start of the present stay inside the arrival tolerances

    // --- Authority.
    double authority_scale = 1.0;  // [Authority::floor, 1]
    double tracking_error = 0;     // m, realised vs planned position at the last tick
    bool derated = false;          // the scale has been lowered at least once ...
    Tick derated_tick = 0;         // ... most recently at this tick
    // The run of steady orders the achieved acceleration is judged against (a pilot is given
    // Ability::response_time to reach a new one).
    bool settling = false;         // an order was in force over the last period
    Vec3 settled_order{};          // m/s^2, the order the present run began with
    Tick settled_tick = 0;         // the tick at which that order began to act

    Phase phase = Phase::Inactive;
    Status status = Status::NoControl;
    Reason reason = Reason::None;

    std::uint8_t side_count = 0;
    std::array<PassingSide, max_side_entries> sides{};  // ascending (kind, other)

    constexpr bool operator==(const AgentMemory&) const = default;
};

// Release B: how far an agent has come with a socket.
enum class DockStage : std::uint8_t {
    Transit,   // on its way to the staging or the waiting point: an ordinary agent
    Staged,    // on the staging point, and next: an ordinary agent that may be let in
    Inside,    // in the corridor, on the way in or waiting there
    Leaving,   // in the corridor, on the way out
};

// One per agent that has to do with a socket. Everything it needs to leave is here, so that a
// socket or an owner that is gone from the snapshot does not leave an agent without a way out.
struct DockMemory {
    Id agent = no_id;
    Id socket = no_id;
    Id owner = no_id;     // a contact
    Id corridor = no_id;  // Socket::corridor
    DockStage stage = DockStage::Transit;
    bool front = false;    // it has the turn: next for its corridor
    bool cleared = false;  // and is counted in the owner's size: nobody is in the way of that
    // Why it gave up its turn or its corridor and lets others try for turn_time; None: it did not.
    Reason stepped_back = Reason::None;
    Tick waiting_since = 0;  // when it was committed to this socket, or last stepped back
    Tick front_since = 0;    // when it was given the turn, or stepped back
    // The clock of a turn, and in the corridor of the way in: when it last came nearer, and how
    // near that was, m. In a turn the distance to the staging point, 0 once it has been on it; in
    // the corridor the depth.
    Tick turn_tick = 0;
    double turn_best = 0;
    // m, how far from the owner's centre the station is that it was last sent to; 0: none yet.
    // Another value is another leg, like a new slot.
    double station = 0;
    // Unit, reference axes, from the owner's centre: where on the sphere it waits. Zero until it
    // has to wait.
    Vec3 waiting_direction{};

    // The socket as it was when the corridor was entered, owner axes. Flown by until the agent is
    // out (docking.h, the slot pose).
    Vec3 position{};            // m
    Vec3 axis{};
    Quat orientation{};
    double funnel_radius = 0;   // m
    double funnel_slope = 0;
    double funnel_depth = 0;    // m, CaptureTolerance::position
    double uncertainty = 0;     // m/s^2, the socket's and the pilot's
    // m/s, the largest at which every depth looked at had a way out; 0: not looked at yet, or none.
    double approach_speed = 0;
    double full_radius = 0;     // m, of the owner, every other socket filled

    // The owner at Memory::tick, reference frame.
    Vec3 owner_position{};          // m
    Vec3 owner_velocity{};          // m/s
    Quat owner_orientation{};
    Vec3 owner_angular_velocity{};  // rad/s

    // What the plan in AgentMemory has beyond release A's: from the end of the schedule to
    // brake_tick this acceleration instead of none, then the retreat, then the brake.
    Vec3 coast_acceleration{};    // m/s^2
    Vec3 retreat_acceleration{};  // m/s^2
    double retreat_time = 0;      // s, counted from brake_tick (plus latency and response)

    // m/s^2: acceleration relative to the owner that nobody ordered, learnt from what the last
    // orders achieved. Never larger than `uncertainty`.
    Vec3 bias{};
    bool capturing = false;  // inside all four capture tolerances at the last tick
    bool ready = false;      // for hold_time
    Tick capture_since = 0;

    constexpr bool operator==(const DockMemory&) const = default;
};

struct GroupMemory {
    Id id = no_id;
    std::uint32_t revision = 0;   // Group::revision at the last committed tick
    bool ready = false;           // as reported
    bool needs_new_route = false;  // latched until the revision changes or progress resumes
    Tick blocked_since = 0;       // first tick of the present run with a Blocked member
    bool has_blocked = false;

    constexpr bool operator==(const GroupMemory&) const = default;
};

struct Memory {
    std::uint32_t version = memory_version;
    // False for Memory{}: nothing committed yet. A fresh Memory accepts any tick, dt, seed
    // and frame revision.
    bool started = false;
    Tick tick = 0;                     // last committed Clock::tick
    double dt = 0;                     // s
    std::uint64_t seed = 0;
    std::uint32_t frame_revision = 0;
    std::uint32_t agent_count = 0;     // entries of `agents` in use
    std::uint32_t group_count = 0;     // entries of `groups` in use
    // Ascending id. Entries at and beyond the counts are unspecified: they are ignored by
    // operator== and hash(), and copied like everything else.
    std::array<AgentMemory, max_agents> agents{};
    std::array<GroupMemory, max_groups> groups{};
    // Release B. Ascending agent id; entries at and beyond the count are unspecified too.
    std::uint32_t dock_count = 0;
    std::array<DockMemory, max_agents> docks{};

    // Equal state: the header fields and the entries in use.
    friend FLIGHTWEAVE_API bool operator==(const Memory& a, const Memory& b);
};

static_assert(std::is_trivially_copyable_v<Memory>);

// A change of reference frame: new_position = old_position - translation and
// new_velocity = old_velocity - velocity, for everything the host supplies from now on.
struct FrameShift {
    Vec3 translation{};              // m
    Vec3 velocity{};                 // m/s
    std::uint32_t new_revision = 0;  // the Clock::frame_revision of the snapshots that follow
};

// Moves every cached position and velocity in `memory` into the new frame, together, and
// stamps the new revision. Directions, distances, timers and offsets in frame axes are not
// affected by a shift. Call it between two steps, on the Memory that will be `previous`.
FLIGHTWEAVE_API void rebase(Memory& memory, const FrameShift& shift);

// Canonical hash of the state that operator== compares, for replay tests: equal memories
// hash equal (a negative zero hashes as zero). Not a cryptographic hash.
FLIGHTWEAVE_API std::uint64_t hash(const Memory& memory);

}  // namespace flightweave
