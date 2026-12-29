# A01 through JetSelect

Acceptance A01 once more, with every drone a rigid body whose nozzle forces come from
[jetselect](https://github.com/plattegruber/jetselect). The coordination, the simulator
loop, the snapshot, the independent swept clearance checker, the acceptance evaluation and
every threshold are those of the reference host (`host/`); only the pilot behind the host's
`Pilot` seam is different. Nothing in the core links jetselect, and nothing here is built
unless `FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE` is on.

| File | What it holds |
|---|---|
| `include/flightweave_jetselect/drone.h` | `fixtures/hardware.json` as a `jetselect::Ship`: 4500 kg, centre of mass (0, 0, 0.12) m, diagonal inertia, 16 continuous trim jets, `Main_01` kept in the layout with `Availability::Disabled` |
| `include/flightweave_jetselect/rigid_body.h` | Sum of the nozzle forces of one step, and the rigid-body integration of one tick |
| `include/flightweave_jetselect/pilot.h` | `fwjet::JetSelectPilot`, a `fwhost::Pilot`: order kind to jetselect command, the shaped setpoint, saturation and tracking records |
| `school_jetselect.cpp` | The runner, `flightweave_school_jetselect` |
| `tests/` | `flightweave_jetselect_tests` (Catch2), registered from `tests/CMakeLists.txt` |

## Commands

With Ninja or Makefiles, as below. With Visual Studio or another multi-configuration generator
add `--config Release` to the build and `-C Release` to `ctest`; the runner is then
`build\examples\jetselect\Release\flightweave_school_jetselect.exe`.

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
          -DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON \
          -DFLIGHTWEAVE_JETSELECT_SOURCE_DIR=/path/to/jetselect     # omit to fetch the pinned revision
    cmake --build build
    ctest --test-dir build -L acceptance          # A01 on the reference host and through JetSelect
    ctest --test-dir build -R "jetselect example" # the example's unit tests

    build/examples/jetselect/flightweave_school_jetselect                          # baseline
    build/examples/jetselect/flightweave_school_jetselect --crossing --shift auto  # A01 in full
    build/examples/jetselect/flightweave_school_jetselect --crossing --trace run.csv --summary-json run.json --per-agent
    python3 tools/plot_trace.py run.csv run.svg

The pinned jetselect revision is `FLIGHTWEAVE_JETSELECT_REVISION` in the top-level
`CMakeLists.txt` (`545b50dc4428a94191fae0e29b6f864b791f1b18`). The runner's first line names
the flightweave version, the jetselect revision it was built from and whether that is the
pinned one, the compiler, and the fixed steps (physics 1/60 s, coordination 1/20 s). It
exits 0 when every assertion of every run holds, 1 when one fails, 2 on bad usage or input.

## What one physics tick does, per body

1. The pilot reads the reference motion of the order in force (`flightweave::reference`)
   at the start and at the end of the tick.
2. It moves its velocity setpoint toward that reference, by no more than the order's
   `acceleration_cap` and the body's `Ability` allow. jetselect goals have no acceleration
   limit, so this is where the scene's 2 m/s² is kept: the drone itself can do 7.5 to
   13 m/s² on its trim jets.
3. One `jetselect::Command`: the attitude the body started with as an explicit
   `Attitude::orientation` goal, and `Translation::match` on the setpoint with the
   setpoint's change over the tick as feedforward (`Translation::free()` for `Coast` and
   before the first order; no step at all for `OrderKind::None`). `control_point` is the
   order's, because flightweave positions are body origins.
4. `jetselect::step`, once, with this body's own `jetselect::Memory`.
5. The returned nozzle forces are summed into a force and a torque about the centre of
   mass and the body is integrated over the tick, once: classical fourth-order Runge-Kutta
   on position, velocity, quaternion and body-axis angular velocity (Euler's equations),
   the quaternion renormalised, in substeps of at most 0.02 rad of turn. At a held attitude
   this is exact constant acceleration. No velocity is written anywhere else.
6. The pilot reports the realised acceleration, whether it saturated, and its tracking
   error; the host turns that into `Agent::feedback` for the next coordination tick.

`docs/design.md` section 8 has the mapping and the reasons; section 15 has the measured
flights.

## What the runner checks and prints

Per run, the reference host's summary (arrival, swept gaps to agents, obstacle and
intruder, peak speed and acceleration recomputed from recorded velocities, statuses, state
hash) with the same pass/fail rules as `flightweave_school`. On top of those, under the
check name `jetselect`, a run fails if jetselect rejected an input, if the inhibited main
engine produced any thrust, if a body turned more than 1 degree from the attitude to keep,
or if `jetselect::step` was not called exactly once per body per tick. Then the execution
record: jetselect status counts, saturated ticks (thrusters and pilot limiter, smallest
force and torque fraction, largest feedforward shortfall), tracking error against the
reference motion and velocity error against the setpoint, station-keeping error of Holds,
realised and asked acceleration, attitude excursion, main engine thrust, trim throttle,
impulse and propellant, the wall time jetselect took, and how far the flight is from the
same flight on the reference host's point masses (`--no-reference` skips that second
flight).

`--crossing --shift auto` flies the baseline, sweeps the intruder through the baseline
paths, flies the crossing, and adds a shifted crossing if the nominal one would have missed
the baseline.

## Measured (GCC 13.3 and Clang 18.1, Release, identical figures)

| | Baseline | Crossing |
|---|---|---|
| Result | PASS | PASS |
| Arrived | 30 of 30, last at 54.883 s | 30 of 30, last at 54.883 s |
| Smallest swept gap | 3.105 m | 3.048 m; 4.773 m to the intruder |
| Peak speed, peak acceleration | 13.3000 m/s, 1.8000 m/s² | 13.2867 m/s, 1.8000 m/s² |
| Saturated ticks (thrusters, limiter) | 0, 0 | 0, 0 |
| Tracking, from the reference motion | 2.274e-13 m | 2.274e-13 m |
| Station keeping (Hold) | 0.1379 m | 0.1399 m |
| Attitude excursion, main engine | 1.006e-16 degrees, 0 N | 1.006e-16 degrees, 0 N |
| State hash | `25e83424b5334d52` | `855df5518b39f1fa` |

These are the flights of the code as merged (the library's start from rest, its handling of
`Ability` and of a late crossing vessel changed after this example was first flown; the
first flights are in `docs/design.md` section 15 beside these).

The flight matches the reference host's to 4.1e-11 m. That is the mapping working, and it
is also a statement about the simulation: the body is exactly the one jetselect is told
about, thrust follows the command within the tick, and nothing disturbs it. Tracking error
and saturation are therefore recorded as (almost) nothing in the acceptance runs.

## Diagnostic options

`--thrust-factor <f>` scales every outlet's thrust cap (jetselect knows; the `Ability` the
library plans with does not). `--true-mass-factor <f>` scales the real mass and inertia
(jetselect is still told the nominal ones). With either, the drone is no longer the
provided one and the runner says so; these are not acceptance runs. They exist to see the
saturation and tracking records move, and two of them fail honestly: a body 15 % lighter
than jetselect is told realises 2.1176 m/s² for 1.8 asked and breaks the scene's limit, and
thrust caps at a tenth leave the rearmost two agents still settling, 0.12 m to 0.31 m from
their berths, when the run ends at 90 s. With weak
jets the library also reports `UnavoidableConflict` whenever a derating lengthens an agent's
brake-out past its neighbour's in the school (109 to 114 agent-ticks at a fifth, 1,632 to
1,701 at a tenth); no clearance is lost in those flights. The table is in
`docs/design.md` section 15.

## Not here

A02 to A05 through JetSelect, a Hold on a moving or rotating frame, thrust lag, noise,
command latency, and `jetselect::estimate_stop` as stopping-distance feedback.
