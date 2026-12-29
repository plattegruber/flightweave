# Unreal integration example

A thin example of putting flightweave into an Unreal 5.9 project, split the way jetselect's
plugin is: an engine-free boundary that is compiled and tested here, and a small engine-facing
sketch on top of it.

## Read this first: what has been compiled and tested

**Nothing in this directory has been compiled against Unreal, and nothing has run in the
engine.** Unreal was not available where this was written. Precisely:

| Part | Files | State |
|---|---|---|
| Unit, quaternion and frame boundary | `Flightweave/Source/FlightweaveRuntime/Public/FlightweaveUnits.h` | **Compiled and tested here**, without Unreal, by GCC 13 and Clang 18, warning-free under `-Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Werror`. Tested against stand-ins for `FVector` and `FQuat` (`tests/fake_unreal.h`). |
| Orders for a pilot | `Flightweave/Source/FlightweaveRuntime/Public/FlightweavePilot.h` | **Compiled and tested here**, the same way. |
| Packaging | `tools/package_unreal.py` | **Run and tested here.** The packaged core is compiled file by file under Unreal's compiler rules (no exceptions, no RTTI) and the tests link against it. |
| Subsystem | `FlightweaveSubsystem.h/.cpp` | **Never compiled.** Written from the engine's documented API. |
| Agent component | `FlightweaveAgentComponent.h/.cpp` | **Never compiled.** The same. |
| Build rules, plugin descriptor | `*.Build.cs`, `Flightweave.uplugin`, `*Module.cpp` | **Never run through UnrealBuildTool.** |

Further limits of what the tests show:

- The stand-ins in `tests/fake_unreal.h` spell out `FVector::operator^`, `FQuat::operator*`
  and `FQuat::RotateVector` as the engine's published source has them. They were written
  from that source, not checked against a running engine. If the engine's formulas differ,
  these tests will not notice.
- MSVC compiles and passes the engine-free tests in CI (`.github/workflows/ci.yml`, job "Unreal
  boundary, MSVC"). That is the boundary and the packaged core, not the engine-facing sketch.
- The sketch is a starting point to be made to compile, not a plugin to install. Expect
  errors on first contact with UnrealBuildTool; the exact message is the most useful thing to
  send back.

### Three things to check once inside the engine

The boundary copies components and flips no axis (see below). That rests on three engine
facts, each a one-line check in any Unreal C++ file:

1. `FVector(1,0,0) ^ FVector(0,1,0)` is `(0,0,1)`.
2. `FQuat(FVector::UpVector, HALF_PI).RotateVector(FVector(1,0,0))` is `(0,1,0)`, and
   `(A * B).RotateVector(V)` equals `A.RotateVector(B.RotateVector(V))`.
3. After `UWorld::SetNewWorldOrigin`, an actor's `GetActorLocation()` has changed by
   `OldOrigin - NewOrigin` as reported by `FCoreDelegates::PostWorldOriginOffset`.

A fourth concerns the sketch only: tickable world subsystems are ticked after the frame's
physics and actor tick groups (`UFlightweaveSubsystem::Tick` relies on it for a moving frame;
the comment there says why).

## The boundary, in one page

Everything Unreal-shaped is converted once, in `FlightweaveUnits.h`, and nowhere else.

| Quantity | Unreal | flightweave | Conversion |
|---|---|---|---|
| Position, radius, offset | cm, `FVector` | m, `Vec3` | `metres()`, `centimetres<FVector>()`; world positions through `position(frame, ...)` |
| Velocity, acceleration | cm/s, cm/s² | m/s, m/s² | the same scale; world velocities through `velocity(frame, ...)` |
| Orientation | `FQuat` X, Y, Z, W, often single precision | `Quat` w, x, y, z, double, unit to 1e-6 | `rotation()` reorders and restores unit length; `unreal_rotation<FQuat>()` |
| Angular velocity | rad/s, world axes (`GetPhysicsAngularVelocityInRadians`) | rad/s, reference axes | `plain()`: unchanged. Never pass degrees. |

**Handedness: no axis is flipped, on purpose.** Unreal draws its axes left-handed and
flightweave's documents say right-handed, but both compute with the same algebra: the same
cross product formula, the same Hamilton product with `a * b` applying `b` first, the same
`v + 2w(q × v) + 2q × (q × v)`, the same `v + ω × r`. A component-for-component copy therefore
commutes with all of them, which is what `tests/test_units.cpp` checks: the conversion of a
cross product is the cross product of the conversions, the conversion of a composed rotation
is the composition of the conversions, a rotated vector converts to the rotation of the
converted vector, and the velocity of a point on a spinning body agrees on both sides. One
test keeps the tempting "negate Y" conversion around to show what it breaks. jetselect's
Unreal plugin copies components the same way, so the two agree. What does not carry over is
anything that names a turning sense in words or goes through Euler angles (`FRotator`, yaw
signs): stay with `FVector` and `FQuat` at this boundary.

**The reference frame.** flightweave wants one non-rotating frame per interaction region.
`WorldFrame` says where its origin is in the Unreal world (m) and how fast it moves (m/s).
`advance()` moves the origin along as time passes; that is not a rebase. `rebased()` installs
a new origin or frame velocity and returns the `flightweave::FrameShift` for
`flightweave::rebase()`, so that the frame the inputs are converted with and the positions
the library remembers change together; doing only one of the two is rejected by `step()`
(`Problem::FrameMismatch`). Unreal's own world-origin shift moves the world coordinates and
the frame origin alike: `world_origin_shifted()` follows it and flightweave is not told.

**Orders.** An order is a reference motion, not a setpoint. `pilot_order()` evaluates
`flightweave::reference()` at the time since the order arrived and converts the result to
Unreal world units: release, apply no force, have this velocity now (with its rate of
change), or keep this control point on this moving location. `tracking_velocity()` reduces
that to the single world velocity a velocity-only pilot can be handed, such as
`UJetselectFlightComputerComponent::SetTargetVelocity`; for a station it adds a capped
closing term, the same rule as the reference host's pilot. jetselect has no acceleration
limit of its own: the demand stays bounded because the velocity handed over never changes
faster than the order's `acceleration_cap` (tested), not because anything clamps it.

## Exports, and builds without a precompiled header

`FlightweaveCore` is built with `PCHUsageMode.NoPCHs`, so nothing from the engine is in a
translation unit unless a header asks for it. The library marks its functions
`FLIGHTWEAVE_API`, the module rules point that at `FLIGHTWEAVECORE_API`, and UnrealBuildTool
expands that to `DLLEXPORT` or `DLLIMPORT`, which only `HAL/Platform.h` defines. A file that
includes a flightweave header before any engine header therefore fails in MSVC with C2143 and
C2086 on `flightweave::DLLEXPORT` (first seen at `status.h`), unless that header is there.

`tools/package_unreal.py` takes care of it: the copy of `flightweave/config.h` it writes into
`FlightweaveCore/Public` includes `HAL/Platform.h`, and every flightweave header that exports
anything includes `config.h` first. This holds for the module itself and for every module
that uses its headers, in any include order. The repository's own `core/include` is left
without the line, so the library stays independent of Unreal.

If you build the module by hand instead of with the script, the recipe is:

1. Copy `core/include/flightweave/*.h` to `FlightweaveCore/Public/flightweave/` and
   `core/src/*` to `FlightweaveCore/Private/Core/`.
2. In the copied `config.h`, add `#include "HAL/Platform.h"` right after `#pragma once`.
3. Use the rules in `FlightweaveCore.Build.cs`: C++20, `NoPCHs`, `bUseUnity = false`, a
   public dependency on `Core`, and
   `PublicDefinitions.Add("FLIGHTWEAVE_API=FLIGHTWEAVECORE_API")`.

Reported working this way with Unreal 5.9, Win64 Development Editor, MSVC: the module
compiled and linked as a DLL, with a second module using the public headers
([flightweave#1](https://github.com/plattegruber/flightweave/issues/1)).

## The tests

    cmake -S unreal/tests -B build-unreal -DCMAKE_BUILD_TYPE=Release
    cmake --build build-unreal --config Release
    ctest --test-dir build-unreal -C Release

packages the plugin into `build-unreal/Plugins`, compiles the core from that package and runs
27 Catch2 test cases plus the packaging test (28 ctest entries; needs Python 3.8 or newer).
The same test cases are also part of the top-level build and its `ctest`, prefixed `unreal:`,
compiled against the repository's own library instead of the package
(`-DFLIGHTWEAVE_BUILD_UNREAL_TESTS=OFF` leaves them out).

| File | What it proves |
|---|---|
| `tests/test_units.cpp` | Vector, orientation and angular-velocity round trips (double and single precision); quaternion order; unit length restored; cross products, rotation composition and vector rotation commute with the conversion; frame-relative positions and velocities; `rebased()` gives exactly the shift `flightweave::rebase()` expects; a world-origin shift changes nothing inside |
| `tests/test_pilot.cpp` | `pilot_order()` against `flightweave::reference()` for every order kind, expiry into the rest velocity (never zero in the world), the station's closing cap, the bound on how fast the handed-over velocity changes |
| `tests/test_flight.cpp` | The subsystem's loop without the engine: bodies kept in cm with single-precision rotations, ALL groups read into one snapshot, ONE `step()` per tick, bodies flown through `pilot_order()`; two schools of three reach their berths. A new frame without `rebase()` is refused. The same world flown in a far, moving frame that is rebased in mid-flight ends in the same Unreal-world positions (largest difference measured here: 1.6e-11 cm over 400 ticks; the test allows 1 cm) |
| `tests/test_package.py` | Packaging again keeps raised capacities and refuses a folder it did not make |

`test_flight.cpp` samples separation at coordination ticks only. The continuous, swept
clearance evidence is the reference host's (`host/`), not this directory's.

## The sketch

`python3 tools/package_unreal.py <YourProject>/Plugins` writes `Plugins/Flightweave` with the
core library copied into the `FlightweaveCore` module (`--max-agents`, `--max-groups` raise
the compile-time capacities; later runs keep them).

- `UFlightweaveSubsystem` (a tickable world subsystem) keeps a fixed coordination clock. Each
  coordination tick it reads every registered agent of every group, every group target and
  every contact into one `flightweave::Snapshot`, calls `flightweave::step` once, and hands
  each agent component its order. Groups are never stepped separately. A rejected tick
  leaves the previous orders in force; they brake by themselves when they expire. Optional
  debug drawing (`bDrawDebug`): proxy spheres coloured by status, the commanded velocity and
  a line to the limiting agent. Drawing never feeds back into coordination.
- `UFlightweaveAgentComponent` makes its actor one agent: realised pose and velocity in,
  an `FFlightweavePilotOrder` out every frame. If the Jetselect plugin sits next to this one
  and the actor has a `UJetselectFlightComputerComponent`, it hands that component
  `SetTargetVelocity(TrackingVelocity)` or `FreeTranslation()` and reports jetselect's
  saturation back as pilot feedback. Attitude is left to the game.

Known gaps of the sketch, beyond never having been compiled: routes, corridors and compound
proxies are not exposed; contacts are single spheres; `RebaseFrame` leaves orders in flight
to be reinterpreted for up to one coordination period (call it right before a tick); nothing
is replicated; `FlightweaveCore` is built without unity files (the library itself compiles as
one merged file, which its CMake build checks, but not yet through UnrealBuildTool; its
`Build.cs` says so).
