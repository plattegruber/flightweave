# Reference host

An acceleration-limited simulator and the evidence tooling around it. It is not part of the
core: it uses the standard library freely and sees flightweave only through its public
headers. Target `flightweave_host`, namespace `fwhost`, headers in `include/flightweave_host/`.

| Header | What it holds |
|---|---|
| `json.h` | Dependency-free JSON reader for the fixtures |
| `scenario.h` | `Scenario`, the `school.json` loader, variants (crossing on/off and shifted, per-agent ability, deadline, origin shift, axis permutation) and the A03 builders |
| `pilot.h` | The `Pilot` seam, `ReferencePilot`, and `reference_model` (the host's independent reading of an order) |
| `coordinator.h` | Snapshot construction from realised state, the `Coordinator` seam, `CoreCoordinator` (`flightweave::step`) and `StandinCoordinator` (straight lines, no avoidance) |
| `simulator.h` | 60 Hz physics / 20 Hz coordination, the `Recording`, state hashes, save and restore, the fixed-step render loop |
| `reassign.h` | `BerthExchange`, a host remedy for an agent that is `Blocked` behind held berths: it hands the berths on |
| `clearance.h` | The independent swept clearance checker |
| `acceptance.h` | Pass/fail evaluation and the per-run `Summary` (text and JSON) |
| `trace.h` | CSV traces, optionally of one agent |
| `intercept.h` | Would the intruder have hit the baseline, and the time shift that makes it |
| `mission.h` | Several groups on moving frames with a membership that changes in flight (A04): the mission, its flight, its own evaluation on the same chord sweep, traces |
| `cases.h` | The acceptance cases A02 to A05, each a battery of flights with its assertions and a report to read |
| `docking.h` | Release B: `DockingSim`, turning vessels, latches, the host's programme, `cut_off_everywhere`, and `StandinDocking`, a stand-in for the coordinator that avoids nobody |
| `docking_check.h` | `DockingChecker`: judges the realised motion of a docking flight, sharing no code with the core |
| `docking_scenes.h` | B01, B02, the scenes that break weak designs (`docs/design-b.md`, section 12) and a random crowd |
| `docking_trials.h` | Families of docking flights: unequal engines, thrust lag, crossing bodies, escorts, bystanders, crews, and a wide random crowd that mixes all of it |

## Commands

With Ninja or Makefiles, as below. With Visual Studio (MSVC) or another multi-configuration
generator: `cmake -S . -B build`, `cmake --build build --config Release`,
`ctest --test-dir build -C Release ...`, and the binaries are in `build\examples\Release\`.

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build
    ctest --test-dir build --output-on-failure          # unit tests, host included, and the acceptance runs
    ctest --test-dir build -L acceptance                # the acceptance runs only (-LE: all but them)

    build/examples/flightweave_school --crossing --shift auto      # A01: baseline, crossing, shifted crossing if needed
    build/examples/flightweave_school --case a02 --out out/a02     # A02: weaker member, against the same runs at full ability
    build/examples/flightweave_school --case a03 --out out/a03     # A03: head-on, ballistic, both permutations, unavoidable
    build/examples/flightweave_school --case a04 --out out/a04     # A04: membership and moving home
    build/examples/flightweave_school --case a05                   # A05: replay, shuffle, render rates, origin shift, bad inputs
    build/examples/flightweave_school --crowd-docking 0 1000       # random docking flights, seeds 0 to 999: the bad ones and a summary
    build/examples/flightweave_school --case b01                   # B01: a turning socket, latch, release, orders cut at every tick
    build/examples/flightweave_school --case b02                   # B02: six drones for four seats, one of them shut for a while
    build/examples/flightweave_school --weak 107:0.5 --deadline 150 --per-agent   # one A02 run on its own
    build/examples/flightweave_school --builtin head-on            # one A03 scene (also ballistic, vertical, unavoidable)
    build/examples/flightweave_school --replay 12 --render-hz 144  # save at 12 s, restore, compare hashes
    build/examples/flightweave_school --trace run.csv --agent 107  # one agent's trace; outcomes unchanged
    build/examples/flightweave_school --debug run.dbg.csv          # the library's AgentDebug records, one row
                                                                   # per agent per coordination tick
    python3 tools/plot_trace.py run.csv run.svg --agent 107        # fixed-view SVG

`flightweave_school` exits 0 only when every acceptance assertion of every run it made
holds. `--standin` swaps the library for the stand-in coordinator; that checks the host and
is never an acceptance run. The acceptance runs are registered with ctest under the label
`acceptance`: `acceptance.a01_school_baseline`, `acceptance.a01_school_crossing`, and one
test per case for the rest (`acceptance.a02_weak_member`, `acceptance.a03_encounters`,
`acceptance.a04_membership_moving_home`, `acceptance.a05_replay_bad_inputs`,
`acceptance.b01_rotating_socket`, `acceptance.b02_assignment_contention`). A case prints
the summary of every run it makes and one line per assertion (`ok` or `FAIL`), and with
`--out <dir>` writes the traces of its main runs there; the A04 mission is written twice,
in the reference frame and in the frame that moves with the leader.

A recording is kept in the coordinates the run began in. `Simulator::rebase` moves the
reference origin in flight (bodies, berths, obstacles, orders in force, the pilots'
references and the library's Memory together, with the next `Clock::frame_revision`); the
moves are taken out of what is recorded, so the checker and the comparison of relative
paths need no knowledge of them. `SimOptions::tamper` damages snapshots on their way to
the library, for the bad-input runs.

Every summary ends with a note on the wall time of `flightweave::step` per coordination
tick (median, p95, p99, max) when the library is the coordinator. `--debug` writes what the
library recorded about each decision: candidate chosen, tier, the limiting body and the
check it limited, the preferred and chosen gaps, the stall stage. Neither changes an
outcome; the state hash is the same with and without them.

## Choices worth knowing

- **School as a group.** `school.json` becomes one `School` group whose frame is a fixed
  point (the centroid of the finishes) with each finish as that agent's slot. A03 agents are
  ungrouped with fixed destinations; the ballistic body is `FlightState::Uncontrolled`.
- **No future data.** The intruder is absent from the snapshot until the tick it appears,
  and from then on is a `Traffic` contact with its present position and velocity, age zero.
- **Pilot seam.** A `Pilot` advances its own body by one physics step and reports the
  acceleration it realised; the simulator never writes a velocity. The reference pilot is a
  point mass that never turns its body; it keeps the control point of an order
  (`position + R * Guidance::control_point`), not the body origin, on the point of a Hold,
  and the `Arrived` feedback is judged at the same point. The scenes of release A all have
  a zero control point. The JetSelect pilot of `examples/jetselect/` integrates thruster forces on a
  rigid body behind the same call (see `pilot.h`, and that directory's README).
- **Arrival.** An agent has arrived when it ends the run inside the finish tolerances and
  has been inside without a break for the final hold time or longer; its arrival time is
  when that hold completed and must not be later than its deadline. The run ends once every
  controlled agent is in that state at the same instant, or at the latest deadline.
- **Limits are measured, not trusted.** Peak acceleration is recomputed from consecutive
  recorded velocities; the swept clearance is recomputed from recorded positions and
  velocities by code that shares nothing with the library's own sweep.
- **A02 deadline.** `--deadline 150` (and `a02_weak_member`) applies to the run and to every
  agent, as the brief words it; the per-agent table shows who would have met 90 s.
- **Intercept.** The crossing "exercises avoidance" when the intruder, swept through the
  recorded baseline paths, comes inside the required 1 m gap. Otherwise `--shift auto` adds
  a run with the appearance time moved (same point, same velocity) so that it does.

## Docking (release B)

`fly_docking` flies a scene with the library. `StandinDocking` gives the orders in the tests of the
host and the checker themselves, so that a fault there is not taken for one of the library. It is no
coordinator: one drone, one socket, no neighbours.

- A body turns only where a scene asks for it (`ReferencePilotOptions::turns`). Everything of
  release A flies as before, bit for bit.
- The checker takes truth only: positions, attitudes and velocities of every physics tick, what
  the host commanded, and the claims of the library (ready). It has no allowance for measurement
  noise. `tests/test_docking_check.cpp` plants a fault for every rule.
- A latched body has the motion of its seat. When it is let go it keeps `v + w x r` of the seat
  and its turn rate; the checker measures that.

All scenes pass but these, which are listed in `tests/test_docking_flight.cpp` as known failures.
Their demands are unchanged; one that fails in another way, or no longer, is an error:

| Scene | What fails |
|---|---|
| 3c, a body stops 19, 21, 22 or 27 m out, 0.5 m/s | the drone does not get ready: it leaves while it has a certified way out |
| crowd, seed 138 of 0 to 199, with noise | `UnavoidableConflict` on 6 ticks; no rule of the checker broken |

The trials of `docking_trials.h` are not on that list. Those that show a fault of the library fail,
until it is repaired: `docs/design-b.md`, sections 12 and 15.

Two expectations differ from the table of the design. In 3b to 3d the drone shut in by the body
may report a conflict that names that body (section 4.2 and risk 14 say so, the table says
none). B02 sets `withdraw_speed` to 1.5 m/s: at the default of 1 m/s the way out took 11.85 s
of the 10 s it may take.
