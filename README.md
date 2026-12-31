# flightweave

Tell a group of independently piloted spacecraft where to go; get back one coordinated order for
each of them, every tick. The orders keep the drones clear of each other, of obstacles and of
traffic that does not yield, with the acceleration each drone really has. A standalone C++20
library with no runtime dependencies, companion to
[jetselect](https://github.com/plattegruber/jetselect): flightweave decides what each drone should
do next, a pilot (for example jetselect) decides how the thrusters do it.

```cpp
namespace fw = flightweave;

fw::Snapshot world;                                   // everything, sampled at one instant
world.clock  = {.tick = tick, .dt = 0.05, .seed = 1};
world.agents = agents;                                // position, velocity, radius, ability, goal

const fw::Result result = fw::step(world, config, *previous, *next, workspace, orders);
std::swap(previous, next);                            // Memory is a plain value

// orders[i]: one fw::Guidance per agent, in ascending id. Between two ticks the pilot asks
const fw::Reference r = fw::reference(orders[i], 0.05, seconds_since_the_order);
// and steers to r.velocity with real thrust, never above orders[i].acceleration_cap.
```

[examples/01_minimal.cpp](examples/01_minimal.cpp) is that program in full, about 100 lines: two drones
fly at each other at 8 m/s, each bound for where the other started. Built and run by the tests:

```
$ build/examples/flightweave_minimal
both hold their destinations at t = 26.35 s; smallest gap 4.475 m (required 1.000 m)
```

## Status

Release A (free flight and formation) is implemented. Release B (rendezvous, assignment) is
implemented, passes its two acceptance cases and is closed **with known limits**: two reviews found
serious faults, which were repaired; a third was stopped early and found one more case, which is open.
Read [what remains and what a host can do](docs/limitations.md#docking) before you rely on it. Its headers may still change. Release C (assembly adapter) is not started. `memory_version` is now 9: rebuild
everything that uses the library; states saved by an earlier build do not load, and `Memory` has grown
from 261 kB to 384 kB, sockets or not.

**Read the [known limitations](docs/limitations.md) before you build on it.** Everything below was
measured in a simulator; the acceptance figures are from one scene per case and one seed. It has not flown in a game.

What works:

| | State |
|---|---|
| A01, the 30-drone school round an obstacle | **Passes** on realised trajectories, with and without the crossing intruder: 30 of 30 arrive, last at 54.883 s; smallest swept gap 3.105 m, 3.048 m with the intruder; 1 m required |
| A01 with JetSelect-driven rigid bodies | **Passes**, same checker, same figures; the bodies follow the reference host's flight to 4.1e-11 m. No saturation, peak 1.8 m/s² |
| A02, one weaker member | **Passes**: agent 107 at 0.5 m/s² flies 7.7 m/s where the others fly 13.3, and arrives at 101.1 s of 150 s allowed |
| A03, head-on and one-sided encounters | **Passes**: 4.5 m to 4.7 m clear in six variants; the deliberately unavoidable one is reported on the first decision |
| A04, membership and a moving home | **Passes**, on a mission the reference host defines, because the brief gives no numbers |
| A05, replay and bad inputs | **Passes**: replay, shuffled input and 24, 60 and 144 Hz render loops are identical tick for tick |
| B01, docking with a turning, moving socket | **Passes**: ready to latch at 31.95 s, at most 2.4 cm and 2.3 cm/s off (5 cm and 5 cm/s allowed); let go with the socket's own velocity; orders cut off at each of 385 ticks broke no rule |
| B02, six drones for four seats | **Passes**: the pinned drone gets its seat, a taken seat is reported and waited for, a drone called back 10 cm before its seat backs out, all four seats filled at 87.50 s; through JetSelect as well |
| Tests | 702 of 702 pass with every option on, with g++ 13.3 (Release). 672 with the default options. One of them holds a docking flight that is a **known failure** (conflicts reported in a crowd, no rule broken), listed with what fails in it ([docs/design-b.md](docs/design-b.md#15-known-risks)). CI runs them with GCC, Clang, AppleClang and MSVC, and under Clang's address and undefined-behaviour sanitizers |
| No heap allocation in `step()` | Measured: none on any tick of any benchmark flight |

What works in tests only, and has not been through an acceptance flight:

| | State |
|---|---|
| Docking in traffic, with noise, lost orders and bodies in the way; `assign()` beyond B02 | **Works, with known limits.** A formation member whose slot is in front of a socket can keep a drone from docking for ever if the vessel has a second socket. A body that crosses a corridor can still come too near now and then: in 6 of 33,244 flights made for it, once with the hulls touching (128 and 18 before). Flown by about 80 scenes, by trials with unequal engines, crossing bodies and escorts, and by random crowds. In 5,000 flights of the hardest crowd 1 broke a rule by a little (17 before the repairs), 4 % reported a conflict, and in 4 % a drone did not dock. Some flights that break a rule are known and open. Read [the limits](docs/limitations.md#docking) first |
| Waypoint routes and corridors | Flown by tests. A corridor is **advisory**: an agent that must go round something leaves it, stays `Valid`, and reports it (`RouteBlocked`, `needs_new_route`). It is not a keep-out |
| Leaving a station that is in the way of a vessel, an obstacle or another formation | Flown by tests and by generated scenes. Local, one body at a time; a few `UnavoidableConflict` reports in the generated scenes are unexplained |
| Command latency, per-axis limits, loss of authority, a control point off the body origin | Unit tests and single flights |
| Compound sphere proxies | Implemented and unit-tested. No whole flight uses them |

What does not work, or is not there:

| | State |
|---|---|
| Cost of one `step()` | The provisional target is 2 ms p95 at 84 agents. It is met when they hardly interact (0.7 ms, was 4.2 ms) and still **missed** when they cross through one another (4.6 ms, was 15.4 ms), GCC. The 30-drone school: 0.17 ms median. 256 crowded agents: 6.9 ms median, 21.7 ms p95, inside the 50 ms period (one single sample in nine runs on a shared machine was not: 70 ms). The speed-up changed no result (35 flights are pinned by hash); what would make the crowded scene faster still changes decisions and is not done ([docs/benchmark.md](docs/benchmark.md)) |
| Crowded schools | Late members used to strand short of their berths (2 of 86, 3 of 88, 11 of 256 agents). They are led round taken berths now, and one of two that shut each other in backs out: over eight small shifts of the scene at 86, 88, 120, 200 and 256 agents everyone arrives in 38 of 40 flights, where it was 4 of 40. An agent can still be shut in between berths that are held. It keeps its clearance and asks for help, and the host remedy (handing berths on, `fwhost::BerthExchange`) is flown and brings it home |
| A hard corridor, a global route | Not implemented |
| The assembly adapter (release C) | Not started |
| Unreal | A thin example. Its engine-free boundary is compiled and tested here with GCC and Clang. Its subsystem and component have **never been compiled here against Unreal** and nothing has run in the engine |
| Windows, macOS | Not built or run here. CI is set up for GCC, Clang, AppleClang, MSVC and Clang's sanitizers and passed on all of them at `7d01652` (31 December 2026), docking included. The numbers on these pages are from GCC 13.3 and Clang 18.1 on Linux |

The commands and the measured output behind each row are in
[docs/acceptance.md](docs/acceptance.md).

## Who decides what

| Owner | Decides |
|---|---|
| **Host** (your simulation) | Time, physics, collisions. Which drones exist, which group each is in, where each group goes, routes, slots and priority. Builds one snapshot per tick and applies nothing but what its pilots do |
| **flightweave** | One order per drone per tick: fly on, change velocity, hold station or stop. Which side to pass on, when to slow down, who gives way. A status and a reason with every order, and a request for help when it has no good answer |
| **Pilot** (for example jetselect) | How the thrusters produce the ordered motion, at the physics rate, within the cap the order carries. Attitude. What to do when the order runs out: the order says it |

The library recommends and never moves anything. It does not own a drone, decide a mission or
close a latch.

## Use it

- **In a CMake project:** `add_subdirectory` this repository and link `flightweave::flightweave`.
  Include `flightweave/flightweave.h`.
- **Anywhere else:** compile `core/src/*.cpp` with `core/include` on the include path. Any C++20
  compiler should do; they also compile as one translation unit.
- **In Unreal:** see [unreal/README.md](unreal/README.md), and read its first section before
  anything else.

Then read [docs/api.md](docs/api.md). The three things most often got wrong:

- **Put every drone of the region in one snapshot.** Two groups stepped separately do not see each
  other.
- **A pilot must do what an order says when it runs out.** By default that is 0.1 s after it was
  issued: brake to the order's `rest_velocity` at its `fallback_brake`. That branch is what the
  library checked.
- **Tell the truth in `Ability`.** The library plans inside the acceleration and braking you
  declare. A drone that has less than it says will be late to stop.

## Build and test

Linux and macOS, GCC or Clang (Makefiles or Ninja):

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --parallel 4
```

Windows, MSVC (a Visual Studio generator):

```bat
cmake -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --parallel 4
build\examples\Release\flightweave_school.exe --crossing --shift auto
```

The second and third lines are the same on both, and they are what CI runs on every platform.
A Visual Studio, Xcode or Ninja Multi-Config build tree holds several configurations: it ignores
`CMAKE_BUILD_TYPE`, builds Debug unless `--config Release` is given, and `ctest` without
`-C Release` there does not find the test programs and reports tests as failed (`Not Run`). Its
binaries are one directory further down: `build\examples\Release\flightweave_school.exe` where
these pages write `build/examples/flightweave_school`. The Windows commands were not run here
(there is no Windows machine behind these pages; CI runs them on windows-2022). The same three
lines were run here with `-G "Ninja Multi-Config"` on Linux: 411 of 411 passed, on the code
before the 38 tests that came with the route round taken berths, the stand-off and the faster `step()`; not run
again since.

672 tests with the default options, eight of them the acceptance flights (`ctest -L acceptance`;
`-LE acceptance` leaves them out) and eight of them flights of the benchmark scenes at 120
to 256 agents, under a minute each (`-LE slow` leaves those out). CMake 3.21 or newer. The tests
use Catch2: an installed copy,
or a download of v3.16.1 at configure time (`-DFLIGHTWEAVE_CATCH2_URL=file:///path/to/v3.16.1.tar.gz`
takes the same archive from disk). `-DFLIGHTWEAVE_BUILD_TESTS=OFF` builds without it.

| Option | Adds |
|---|---|
| `-DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON` | A01 through JetSelect. Fetches jetselect at the pinned revision, or uses `-DFLIGHTWEAVE_JETSELECT_SOURCE_DIR=<checkout>` |
| `-DFLIGHTWEAVE_BUILD_BENCHMARKS=ON` | `flightweave_benchmark`, see [docs/benchmark.md](docs/benchmark.md) |
| `-DFLIGHTWEAVE_MAX_AGENTS=256`, `-DFLIGHTWEAVE_MAX_GROUPS=32` | Capacity of `Memory`, fixed at compile time |

The engine-free tests of the Unreal boundary (`unreal:` in the `ctest` list) are on by default
and are part of the 672; `-DFLIGHTWEAVE_BUILD_UNREAL_TESTS=OFF` leaves them out. The option
does nothing with `-DFLIGHTWEAVE_BUILD_TESTS=OFF`.

## Fly the 30-drone scene

Headless. It prints a summary per run and exits nonzero if an acceptance assertion fails.

```sh
build/examples/flightweave_school --crossing --shift auto --trace out/school.csv
python3 tools/plot_trace.py out/school.csv out/school.svg
```

```
min swept gap   3.048 m (agent 104 vs agent 110, t=39.067 s, tick 2345); required 1.000 m
  intruder      4.773 m (agent 111 vs intruder 902, t=33.128 s, tick 1988)
arrived         30 of 30, last at 54.883 s
result          PASS
```

![The 30-drone school with the crossing intruder](docs/img/a01_crossing.svg)

The runner flies the baseline first and writes its trace as `out/school.baseline.csv`. The plot
needs Python 3 and nothing else. `flightweave_school --case a02` (and `a03`, `a04`, `a05`) flies
a whole acceptance case; `--help` lists the rest.

## Why did that drone change course?

Trace one agent. Outcomes do not change: the state hash is the same with and without the trace.

```sh
build/examples/flightweave_school --crossing --agent 111 \
    --trace out/a111.csv --debug out/a111.dbg.csv
```

`out/a111.csv` has what the drone did, one row per traced physics tick: position, velocity, the
order in force, its status and reason, the body the library named as limiting, and the realised
gap to the nearest body. `out/a111.dbg.csv` has why, one row per coordination tick, straight from
the library's `AgentDebug` record. The row where agent 111 first reacts to the intruder:

| Column | Value at tick 502, t = 25.100 s | Meaning |
|---|---|---|
| `reason` | `avoiding traffic` | |
| `candidate` | 6 | A tangent manoeuvre, see [docs/tuning.md](docs/tuning.md#reading-a-debug-row) |
| `tier` | 0 | Clear on every check |
| `limiter_kind`, `limiter_id` | `contact`, 902 | The intruder |
| `pref_gap`, `pref_time` | 2.681 m, 7.965 s | What its preferred manoeuvre would have come to |
| `sel_gap`, `sel_time` | 4.915 m, 8.030 s | What the chosen one is predicted to keep |
| `required_gap` | 1.250 m | The hard gap, tracking tolerance included |
| `sel_ax`, `sel_ay`, `sel_az` | −0.499, 0.430, 0.420 m/s² | The order |
| `changed` | 38 | Bits: candidate, limiter and phase changed on this tick |

So: 3.1 s after the intruder appeared, 111 saw that its own course would pass 2.7 m from it eight
seconds later, inside the comfort distance, and turned gently to keep 4.9 m. It realised 4.773 m.

## Reproduce a bad frame

A run is a pure function of its command line. The summary prints the seed (it comes from the
scenario file) and every finding carries its tick, so the report to send is the command, the seed
and the tick.

- **Same build:** run the command again. Orders and state are identical bit for bit, and so is the
  `state hash` line. Then read the tick in the `--debug` file.
- **From the middle:** `--replay 12` saves the whole state at 12 s, restores it into a second
  simulator and compares the rest of the flight tick by tick. A divergence is reported with its
  first tick.

  ```
  note            replay: saved at 12 s and restored, 2574 ticks compared, state hashes identical; repeated run identical over 3294 ticks
  ```

- **In your own host:** keep the `Snapshot` arrays and the `Memory` you passed as `previous` for
  the tick in question. Calling `step` with them again gives the same orders. `fw::hash(memory)`
  and `fw::hash(orders)` are the two numbers to log per tick.

Across compilers and CPUs results agree to tolerance only, not bit for bit.

## Where to look

- [docs/limitations.md](docs/limitations.md): what each safety claim assumes, what is not
  supported, what is slow, what is weak
- [docs/api.md](docs/api.md): the API, its conventions, what a pilot must do, memory and capacity
- [docs/tuning.md](docs/tuning.md): the art-direction parameters, the two presets, and what to do
  about a stuck group
- [docs/acceptance.md](docs/acceptance.md): the evidence, case by case, with commands
- [docs/benchmark.md](docs/benchmark.md): what one `step()` costs at 30, 84 and 256 agents
- [docs/design.md](docs/design.md): the internal design record, with the algorithm, the flights
  that shaped it and the full list of risks
- [host/README.md](host/README.md): the reference simulator and the independent clearance checker
- [examples/jetselect/README.md](examples/jetselect/README.md): the JetSelect pilot
- [docs/brief/](docs/brief): the developer brief, integration contract and acceptance tests
- [core/include/flightweave/](core/include/flightweave): the public headers, documented field by
  field

## Pin record

What the numbers on these pages were measured with.

| | |
|---|---|
| flightweave | 0.1.0 |
| jetselect | `545b50dc4428a94191fae0e29b6f864b791f1b18` (`FLIGHTWEAVE_JETSELECT_REVISION`) |
| Compilers | g++ 13.3.0 and clang++ 18.1.3, Ubuntu 24.04, x86-64 |
| Build | CMake 3.28, `-DCMAKE_BUILD_TYPE=Release`: `-O3 -DNDEBUG -std=c++20`, no `-march`, no LTO |
| Core flags | `-fno-exceptions -fno-rtti -ffp-contract=off`, and `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Werror`. MSVC: `/W4 /WX /permissive- /GR- /fp:precise`, `_HAS_EXCEPTIONS=0` |
| Fixed step | Physics 1/60 s, coordination 1/20 s |
| Seed | 47031, from `fixtures/school.json` |
| Capacity | `FLIGHTWEAVE_MAX_AGENTS` 256, `FLIGHTWEAVE_MAX_GROUPS` 32 |
| Test framework | Catch2 3.16.1, tests only |

## Provenance and licence

No third-party code is incorporated in the library, the host, the examples or the tools. Catch2
(BSL-1.0) is fetched at configure time for the tests and is not part of any library target.
jetselect is fetched, or supplied by you, for one example only; the core never links it.

The algorithm is this project's own (a fixed set of attainable manoeuvres, each checked together
with its brake-to-rest contingency, see [docs/design.md](docs/design.md)). It draws on published
ideas and uses none of their code:

- flock terms (cohesion, alignment, separation): C. Reynolds, "Flocks, herds and schools: a
  distributed behavioral model", SIGGRAPH 1987, and <https://www.red3d.com/cwr/boids/>
- reasoning about closest approach in velocity space: P. Fiorini and Z. Shiller, "Motion planning
  in dynamic environments using velocity obstacles", IJRR 1998; J. van den Berg et al.,
  "Reciprocal n-body collision avoidance" (ORCA), ISRR 2009; and "Reciprocal collision avoidance
  with acceleration-velocity obstacles", ICRA 2011. No reciprocity is assumed here and no linear
  program is solved
- keeping a checked braking manoeuvre in hand at all times: related to inevitable collision
  states, T. Fraichard and H. Asama, "Inevitable collision states: a step towards safer
  robots?", Advanced Robotics 2004
- seeded variation: the splitmix64 finaliser (S. Vigna, public domain). Hashes: FNV-1a

**The licence is to be decided by the owner.** Until then the repository states none.

Found a problem? Please open an issue with the command, the seed and the tick.
