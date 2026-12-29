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
| `clearance.h` | The independent swept clearance checker |
| `acceptance.h` | Pass/fail evaluation and the per-run `Summary` (text and JSON) |
| `trace.h` | CSV traces, optionally of one agent |
| `intercept.h` | Would the intruder have hit the baseline, and the time shift that makes it |

## Commands

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build
    ctest --test-dir build --output-on-failure          # unit tests, host included, and the A01 runs
    ctest --test-dir build -L acceptance                # the acceptance runs only (-LE: all but them)

    build/examples/flightweave_school --crossing --shift auto      # A01: baseline, crossing, shifted crossing if needed
    build/examples/flightweave_school --weak 107:0.5 --deadline 150 --per-agent   # A02
    build/examples/flightweave_school --builtin head-on            # A03 (also ballistic, vertical, unavoidable)
    build/examples/flightweave_school --replay 12 --render-hz 144  # A05: save at 12 s, restore, compare hashes
    build/examples/flightweave_school --trace run.csv --agent 107  # one agent's trace; outcomes unchanged
    build/examples/flightweave_school --debug run.dbg.csv          # the library's AgentDebug records, one row
                                                                   # per agent per coordination tick
    python3 tools/plot_trace.py run.csv run.svg --agent 107        # fixed-view SVG

`flightweave_school` exits 0 only when every acceptance assertion of every run it made
holds. `--standin` swaps the library for the stand-in coordinator; that checks the host and
is never an acceptance run. The A01 runs are registered with ctest under the label
`acceptance` (`acceptance.a01_school_baseline`, `acceptance.a01_school_crossing`); the A02,
A03 and A05 runs join them when configured with `-DFLIGHTWEAVE_REGISTER_ACCEPTANCE=ON`.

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
  point mass; the JetSelect pilot of `examples/jetselect/` integrates thruster forces on a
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
