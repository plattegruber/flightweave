// The docking flights of docs/design-b.md, section 12: B01, B02, the scenes that break weak
// designs, those of the second review, and a crowd grown from a seed.
//
// They are data and small scripts for the flight loop of docking.h, flown with flightweave::step
// and judged by the checker of docking_check.h and by what each scene says it must show. A scene
// states what is REQUIRED; what a prototype once measured is in docs/design-b.md, to compare with.
//
// Until step() takes sockets every one of them comes back `refused` (Problem::NotImplemented) and
// counts as not flown, never as passed: see step_takes_sockets().
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "flightweave_host/cases.h"
#include "flightweave_host/docking.h"

namespace fwhost {

// --- The bodies of the fixtures -------------------------------------------------------------

inline constexpr Id docking_owner = 9;  // the id of the vessel in every scene with only one

// The school's drone with a shoe on +z and thrusters that can turn it.
DroneSpec docking_drone(Id id, Vec3 position, Vec3 velocity = {3, 0, 0});
// A sphere, and the cassette of 14 x 24 x 11.3 m. Both at the origin, 3 m/s along x.
VesselSpec docking_ball(double radius, Vec3 spin, Vec3 velocity = {3, 0, 0});
VesselSpec docking_cassette(Vec3 spin, Vec3 velocity = {3, 0, 0});
// A socket on such a sphere where `direction` leaves it, the drone's +z pointing inward; and one on
// the underside of the cassette (or of anything), axis -z, the drone turned like its owner.
flightweave::Socket socket_on_ball(Id id, Vec3 direction, double radius);
flightweave::Socket seat_below(Id id, double x, double y, double z = -5.65);

// S of docs/design-b.md for this drone at the owner of this socket, as long as nobody docked there
// reaches out of its proxy: inside it an agent has to be in a corridor.
double keep_out(const DockingScene& scene, const flightweave::Socket& socket,
                const DroneSpec& drone);

// --- B01 and B02 ------------------------------------------------------------------------------

// The approach of B01 alone, without a latch, with another spin and another start.
DockingScene scene_b01_approach(Vec3 spin = {0, 0, 0.1}, Vec3 start = {80, 30, 20});
// All of B01: in, five seconds of ready, ten latched, out.
DockingScene scene_b01();
DockingScene scene_b02();

// B01: the whole flight, then cut off at every coordination tick from entry to latch, 15 s each.
CaseReport run_b01(const CaseOptions& options = {});
// B02, with a coordinator and an assign() that answer.
CaseReport run_b02(const CaseOptions& options = {});

// --- The others ---------------------------------------------------------------------------------

struct DockingCase {
    std::string name;  // the number of the table in design-b.md first, where it has one
    std::string must;  // one line
    std::function<CaseReport()> run;
};
std::vector<DockingCase> docking_cases();

// One or two vessels, one to eight drones, latency, noise, pushes, cancellations and undockings,
// all from the seed.
DockingScene scene_crowd(std::uint64_t seed);
// Seeds first .. first + count - 1.
CaseReport run_crowd(std::uint64_t first, int count);

}  // namespace fwhost
