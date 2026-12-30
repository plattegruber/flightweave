// The reference host for release B: vessels that move and turn, sockets on them, latches, and the
// host's side of the life of a docking (docs/design-b.md, sections 2, 5 and 12).
//
// Same seams as the other flights: a Pilot per body advances its own state at 60 Hz, a Coordinator
// is asked 20 times a second on one snapshot of the truth, and everything asserted afterwards is
// read from what really happened, by a checker that shares no code with the core
// (docking_check.h). What is new:
//
//   VESSELS move and turn as the scene says: constant velocity and constant angular velocity but
//   for the accelerations it is given. They are bodies on rails; nothing the drones do moves them.
//
//   A LATCHED DRONE is part of its owner. Its pilot sleeps. It is where the latch caught it, in the
//   owner's axes, is drawn into the seat at latch_speed and latch_rate, and from then on rides the
//   seat exactly. Nothing jumps.
//
//   LETTING GO changes nothing about the body: it has the velocity of the place it was latched at,
//   V + w x r, and its owner's turn rate. Its pilot wakes with that. (While the latch is still
//   drawing it in, the place is where it is, and the drawing in ends.)
//
//   THE HOST PROGRAMME decides who goes where, when a latch closes and who may leave, in the way
//   docking.h of the library lays down. Standing rules, on every coordination tick before the
//   snapshot is made: a drone whose last order said ReadyToLatch (for latch_after seconds without
//   a break) is latched; one whose last order said ReadyToRelease is let go. Everything else is in
//   scripts: a list of steps, each waits for its condition and then acts, one after the other.
//
//   THE LINK loses and delays orders: `latency` coordination periods from the snapshot to the
//   pilot, single orders lost, or all of them from some moment on (without_orders()).
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/docking_check.h"
#include "flightweave_host/pilot.h"

namespace fwhost {

// --- A scene: plain data, and the host's programme -------------------------------------------

struct VesselSpec {
    Id id = no_id;
    flightweave::ContactKind kind = flightweave::ContactKind::Obstacle;
    BodyState start{};
    double radius = 0;  // m, the proxy given to the library, and the checker's sphere
    HullBox hull{};     // absent: the hull is that sphere
    // From these times on it accelerates like this, reference axes.
    struct Leg {
        double from = 0;  // s
        Vec3 acceleration{};
        Vec3 angular_acceleration{};
    };
    std::vector<Leg> legs;  // ascending `from`; before the first: none
    bool declares = true;   // the snapshot says so (Contact::acceleration)
    double velocity_uncertainty = 0;  // Traffic only, see Contact
    double acceleration_bound = 0;
    bool appears = true;  // false: a script brings it in (DockingSim::place_vessel)
};

struct DroneSpec {
    // As it is at the start and as the host describes it to the library. Position, velocity,
    // attitude and turn rate are the truth at t = 0, except for a drone that starts latched
    // (FlightState::Excluded with a docking.socket): it starts in its seat.
    flightweave::Agent agent{};
    HullBox hull{{1.902, 2.008, 1.527}, {}};  // fixtures/hardware.json, dimensions_m
};

class DockingSim;

// One step of the host's programme.
struct HostStep {
    std::string name;  // for the log
    std::function<bool(DockingSim&)> when;
    std::function<void(DockingSim&)> act;
};
using HostScript = std::vector<HostStep>;

// Errors of the host's own measurement of an agent, standard deviations; the truth is untouched.
struct MeasurementNoise {
    double position = 0;  // m, per axis; likewise below
    double velocity = 0;  // m/s
    double angle = 0;     // rad
    double rate = 0;      // rad/s
};

inline constexpr double never = std::numeric_limits<double>::infinity();

struct DockingResult;

struct DockingScene {
    std::string name;
    std::string what;  // one line: what it is there to show
    std::uint64_t seed = 1;
    int physics_hz = 60;
    int coordination_hz = 20;
    double duration = 90;  // s

    std::vector<VesselSpec> vessels;
    std::vector<DroneSpec> drones;
    std::vector<flightweave::Socket> sockets;
    std::vector<flightweave::Group> groups;
    flightweave::Config config{};

    // The host.
    double latch_after = 0;   // s of ReadyToLatch before it latches; never: it does not
    bool lets_go = true;      // releases on ReadyToRelease
    std::vector<HostScript> scripts;
    // Called on every coordination tick, after the rules and the scripts, before the snapshot.
    std::function<void(DockingSim&)> watch;
    std::function<bool(DockingSim&)> done;  // ends the flight before `duration`

    // The bodies and the link.
    ReferencePilotOptions pilot{};  // `turns` is always on here
    // Empty: a ReferencePilot with these options.
    std::function<std::unique_ptr<Pilot>(const DroneSpec&)> pilot_factory;
    int latency = 0;                // coordination periods from the snapshot to the pilot
    std::function<bool(DockingSim&, Id)> loses;  // this order never arrives
    bool pilot_sees_sockets = true;  // PilotInput::socket, from the truth at 60 Hz
    bool feedback = true;            // Agent::feedback
    MeasurementNoise noise{};
    std::uint64_t shuffle_seed = 0;  // non-zero: the arrays of every snapshot are shuffled

    double latch_speed = 0.05;  // m/s
    double latch_rate = 0.035;  // rad/s

    DockingCheckOptions check{};
    // Called with everything the checker is shown, a frame per physics tick: a recording.
    std::function<void(const DockingFrame&)> record;
    // Conflicts (Status::UnavoidableConflict) this flight may have. Anything but 0 is a scene that
    // says why.
    std::uint64_t conflicts_allowed = 0;
    // What it must show, beside a clean checker: adds failures.
    std::function<void(const DockingResult&, std::vector<Failure>&)> expect;
};

// --- What it leaves behind ---------------------------------------------------------------------

// What a drone went through, taken from the orders and from the host's own acts. Times in s, < 0:
// it did not happen.
struct DroneOutcome {
    Id id = no_id;
    double on_station = -1;   // first Phase::Align
    double entered = -1;      // first order of kind Approach
    double ready = -1;        // first ReadyToLatch
    double latched = -1;      // last time
    double granted = -1;      // first ReadyToRelease
    double released = -1;     // last time it was let go
    double left = -1;         // the last order of kind Approach was replaced by an ordinary one
    std::uint64_t entries = 0;     // times it was let into a corridor
    std::uint64_t conflicts = 0;   // ticks with Status::UnavoidableConflict
    std::uint64_t turned_back = 0;  // times it changed from FinalApproach or ReadyToLatch to Withdraw
    int worst_tier = 0;  // of the candidates chosen in flight; needs the debug records
    double nearest_vessel = flightweave::infinity;  // m, least centre distance, while flying
    flightweave::Phase phase = flightweave::Phase::Inactive;  // of the last order
    flightweave::Status status = flightweave::Status::NoControl;
    flightweave::Reason reason = flightweave::Reason::None;
    flightweave::FlightState state = flightweave::FlightState::Active;
    // Coordination ticks by Reason of the order issued.
    std::array<std::uint64_t, 64> reasons{};
    std::uint64_t count(flightweave::Reason r) const {
        return reasons[static_cast<std::size_t>(r) % reasons.size()];
    }
};

struct DockingResult {
    std::string scene;
    // The coordinator committed nothing at all: the flight never began. `problem` says why; with
    // a core that has no sockets yet it is Problem::NotImplemented.
    bool refused = false;
    flightweave::Problem problem = flightweave::Problem::None;
    double time = 0;  // s, flown
    std::uint64_t rejected_ticks = 0;
    std::vector<DroneOutcome> drones;  // parallel to DockingScene::drones
    DockingReport check;
    std::map<std::string, double> marks;  // what the scripts set down, DockingSim::mark
    std::vector<std::string> log;     // what the host did, and every change of phase
    std::vector<Failure> failures;    // of the scene's own expectations and of its scripts
    std::uint64_t order_hash = 0;     // of every order of every tick, in order
    std::uint64_t state_hash = 0;     // of the state it ended in
    bool passed() const { return !refused && failures.empty() && check.clean(); }
    const DroneOutcome* find(Id id) const;
    double mark(const std::string& name) const;  // -1: never set
    std::uint64_t conflicts() const;
};
std::string format_docking(const DockingResult& result, bool with_log = false);

// --- The flight --------------------------------------------------------------------------------

// The arrays a snapshot with sockets points into.
struct DockingBuffers {
    SnapshotBuffers base;
    std::vector<flightweave::Socket> sockets;
};

// A copy is this very instant once more, and shares the coordinator: only one of the two may go on
// asking it. without_orders() is the copy that does not.
class DockingSim {
public:
    // The coordinator and the scene must outlive it. nullptr: nobody ever gives an order.
    DockingSim(const DockingScene& scene, Coordinator* coordinator);
    DockingSim(const DockingSim&);
    DockingSim& operator=(const DockingSim&) = delete;

    // One physics tick, with a coordination tick before it when one is due. False once finished.
    bool step();
    void run();
    void run_for(double seconds);
    bool finished() const { return finished_; }

    // This instant, from here on without any order: whatever is on its way still arrives. The
    // checker comes along with a fresh report, which is how a cut-off is judged.
    DockingSim without_orders() const;

    // What a script may ask.
    double time() const;
    double coordination_dt() const;
    std::uint64_t tick() const { return tick_; }
    flightweave::Tick coordination_tick() const { return coordination_; }
    const DockingScene& scene() const { return *scene_; }
    std::size_t drone(Id id) const;   // index; scene().drones.size() when unknown
    std::size_t vessel(Id id) const;  // likewise
    const BodyState& body(Id id) const { return bodies_[drone(id)]; }
    const BodyState& vessel_body(Id id) const { return vessels_[vessel(id)].body; }
    const flightweave::Guidance& order(Id id) const { return answers_[drone(id)]; }  // last issued
    const flightweave::Guidance& order_in_force(Id id) const { return orders_[drone(id)]; }
    const DroneOutcome& outcome(Id id) const { return outcomes_[drone(id)]; }
    // The shoe of a drone against a socket; depth infinity if the socket is unknown. The scene's
    // own socket is used, also when it is not reported any more.
    ShoeError shoe(Id drone, Id socket) const;
    double centre_distance(Id drone, Id vessel) const;
    const DockingChecker& checker() const { return checker_; }
    Coordinator* coordinator() const { return coordinator_; }
    // The snapshot of the last coordination tick, and what came of it.
    const flightweave::Snapshot& snapshot() const { return buffers_.base.snapshot; }
    const flightweave::Result& result() const { return last_result_; }
    // The world as the host would describe it now, for assign(). `shuffle` non-zero: in another
    // order. Without the noise of its measurements.
    void describe_world(DockingBuffers& out, std::uint64_t shuffle = 0) const;
    // Of the last coordination tick; nullptr if there is none, or the coordinator has none.
    const flightweave::GroupReport* group_report(Id group) const;

    // What a script may do. All of it is in the next snapshot.
    flightweave::Agent& agent(Id id) { return agents_[drone(id)]; }  // command, group, state ..
    flightweave::Socket* socket(Id id);                               // state, pose; nullptr: gone
    std::vector<flightweave::Socket>& sockets() { return sockets_; }
    std::vector<flightweave::Group>& groups() { return groups_; }
    void commit(Id drone, Id socket);    // command Approach
    void withdraw(Id drone);             // command Withdraw, the socket as it is
    void forget(Id drone);               // command None, no socket
    void latch(Id drone);                // into the socket it is committed to, ready or not
    void let_go(Id drone);               // granted or not; command Withdraw
    void push(Id drone, Vec3 acceleration);  // until it is given another one
    void report_vessel(Id vessel, bool reported);  // false: it is there, but not in the snapshot
    void place_vessel(Id vessel, const BodyState& state);  // appears, or is elsewhere from now on
    void remove_vessel(Id vessel);
    void accelerate_vessel(Id vessel, Vec3 acceleration, Vec3 angular_acceleration = {});
    void stop_orders() { silent_ = true; }
    void note(const std::string& text);
    // What a script wants to remember: part of the flight, so that a scene can be flown twice and
    // branched. -1 when never set.
    double mark(const std::string& name) const;
    void set_mark(const std::string& name, double value) { marks_[name] = value; }
    void expect(bool holds, const std::string& what);  // a failure of the scene if it does not
    // Moves the reference origin, as Simulator::rebase.
    bool rebase(Vec3 translation);

    // Save and restore of the coordinator's memory as bytes, in place: what a host does that is
    // stopped and started again in the middle of a docking. False if the coordinator cannot.
    bool save_and_restore();

    DockingResult finish();  // the result as it stands; expectations are judged here

private:
    struct Vessel {
        BodyState body{};
        Vec3 acceleration{};
        Vec3 angular_acceleration{};
        std::size_t leg = 0;
        bool present = true;
        bool reported = true;
    };
    struct Mount {  // where a latched body is, in its owner's axes
        std::size_t vessel = 0;
        flightweave::Socket socket{};
        Vec3 offset{};  // m, of the shoe from the socket
        Vec3 twist{};   // rad, of the attitude from the docked one, owner axes
    };
    void coordinate();
    // One order into the link (nullptr: nothing was sent, or it was lost), and out of it whatever
    // has been on its way for `latency` periods.
    void deliver(std::size_t drone, const flightweave::Guidance* order);
    void host_programme();
    void take_orders(const TickOutput& out);
    void observe(std::size_t drone, const flightweave::Guidance& order);
    void show_checker(bool with_claims);
    BodyState mounted(const Mount& mount, std::size_t drone) const;
    void advance_vessels(double h);
    void advance_drones(double h);
    std::uint64_t hash_state() const;

    const DockingScene* scene_;
    Coordinator* coordinator_;
    std::uint64_t tick_ = 0;
    std::uint64_t ratio_ = 3;
    flightweave::Tick coordination_ = 0;
    std::uint64_t end_tick_ = 0;
    bool finished_ = false;
    bool silent_ = false;

    std::vector<flightweave::Agent> agents_;  // what the host says of them
    std::vector<BodyState> bodies_;           // what is true
    std::vector<Vessel> vessels_;
    std::vector<flightweave::Socket> sockets_;
    std::vector<flightweave::Group> groups_;
    std::vector<Mount> mounts_;
    std::vector<Vec3> push_;
    std::vector<std::unique_ptr<Pilot>> pilots_;

    // Orders: last issued, in force, and on the way (oldest first; .id == no_id: it was lost).
    std::vector<flightweave::Guidance> answers_;
    std::vector<flightweave::Guidance> orders_;
    std::vector<char> has_order_;
    std::vector<std::uint64_t> received_;  // physics tick
    std::vector<std::vector<flightweave::Guidance>> on_the_way_;
    std::vector<Vec3> velocity_before_;
    std::vector<double> short_of_;  // m/s, what the clamps took off the demand since then

    std::vector<std::size_t> script_at_;
    std::vector<double> ready_since_;
    std::uint64_t noise_state_ = 0;
    std::uint32_t frame_revision_ = 0;

    std::vector<DroneOutcome> outcomes_;
    std::map<std::string, double> marks_;
    std::vector<std::string> log_;
    std::vector<Failure> failures_;
    std::uint64_t order_hash_ = 0xCBF29CE484222325ULL;
    std::uint64_t committed_ticks_ = 0;
    std::uint64_t rejected_ticks_ = 0;
    flightweave::Problem first_problem_ = flightweave::Problem::None;
    flightweave::Result last_result_{};

    DockingBuffers buffers_;
    DockingChecker checker_;
    DockingFrame frame_;
};

// The checker for this scene, as DockingSim uses it: to judge a recording again.
DockingChecker docking_checker(const DockingScene& scene);

// The capacities this scene needs.
flightweave::Limits docking_limits(const DockingScene& scene);

// Flies the scene with flightweave::step (debug records on: outcomes have their worst tier).
DockingResult fly_docking(const DockingScene& scene);
// With any coordinator.
DockingResult fly_docking(const DockingScene& scene, Coordinator& coordinator);

// Orders cut off at every coordination tick, or every `stride`-th, from the first order of kind
// Approach until the drone is latched for the first time or the flight is over; each branch is
// flown `after` seconds on, with `disturb` applied to it first if given (a push).
struct CutOffReport {
    std::uint64_t cuts = 0;
    std::uint64_t broken = 0;      // branches with any violation
    std::uint64_t left_funnel = 0;  // Funnel, Tilt or OwnerGap
    std::uint64_t touched = 0;      // Hull
    double least_room = flightweave::infinity;  // m, in the funnel
    double least_hull = flightweave::infinity;  // m
    double longest_inside = 0;  // s, after the cut
    double worst_time = -1;     // s, the first broken cut
    DockingReport worst;        // its report
    DockingResult flight;       // the flight that was not cut
};
CutOffReport cut_off_everywhere(const DockingScene& scene, Coordinator& coordinator, Id drone,
                                double after = 15.0, int stride = 1,
                                const std::function<void(DockingSim&)>& disturb = {});

// --- assign(), as a host calls it ----------------------------------------------------------------

struct Assignment {
    flightweave::AssignResult result{};
    std::vector<flightweave::Match> matches;
    std::vector<flightweave::Seat> seats;
    const flightweave::Match* match(Id agent) const;
    const flightweave::Seat* seat(Id socket) const;
};
// On the world as it is now (before the first tick too). `shuffle` non-zero: the arrays shuffled.
// The memory is the core's; a coordinator without one counts as fresh.
Assignment ask_assign(DockingSim& sim, const flightweave::MatchPolicy& policy = {},
                      std::uint64_t shuffle = 0);

// --- What this build of the library can do -------------------------------------------------------

// Does step() take a snapshot with sockets, does assign() answer? False while they are stubs.
bool step_takes_sockets();
bool assign_answers();

// --- A stand-in --------------------------------------------------------------------------------

// NOT a solution to anything, and no part of any acceptance run: brings each committed drone to
// its staging point in a straight line, in along the axis, and out again, with orders of the same
// kinds and fields as the library's. No avoidance, no certificate, one drone per corridor. It is
// there so that the host, the pilots and the checker can be shown to work without the core, as
// StandinCoordinator is for free flight. Scenes for it must leave the straight lines free.
struct StandinDockingOptions {
    double staging_gap = 4.0;     // m
    double cruise_speed = 6.0;    // m/s
    double retreat = 1.5;         // m/s^2
    double withdraw_speed = 1.0;  // m/s
    std::uint32_t grace_ticks = 1;
};
class StandinDocking final : public Coordinator {
public:
    explicit StandinDocking(StandinDockingOptions options = {});
    const char* name() const override { return "stand-in docking (no avoidance)"; }
    TickOutput step(const flightweave::Snapshot& world) override;
    std::vector<std::byte> save() const override;
    bool restore(std::span<const std::byte> state) override;
    std::uint64_t state_hash() const override;

private:
    struct Record {
        Id agent = no_id;
        Id socket = no_id;
        std::uint64_t inside = 0;        // 1: in the corridor
        std::uint64_t has_since = 0;     // 1: within the tolerances ..
        std::uint64_t within_since = 0;  // .. since this tick
    };
    Record& record(Id agent);
    StandinDockingOptions options_;
    std::vector<Record> records_;
    std::vector<flightweave::Guidance> output_;
};

}  // namespace fwhost
