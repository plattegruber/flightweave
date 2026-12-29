# flightweave

Tell a group of independently piloted spacecraft where to go; get back coordinated guidance for
each one, every tick. A standalone C++20 library with no runtime dependencies, companion to
[jetselect](https://github.com/plattegruber/jetselect): flightweave decides what each drone should
do next, a pilot (for example jetselect) decides how the thrusters do it.

**Early and moving fast.** The public headers may still change. This page is kept current with
what works and what is in progress.

## Status

| | State |
|---|---|
| Core `flightweave::step` (release A: free flight, formation, traffic, routing) | Implemented. See [docs/design.md](docs/design.md) |
| A01, the 30-drone school round an obstacle, reference host | **Passes** on realised trajectories, with and without the crossing intruder (30 of 30 arrive at 54.9 s, minimum swept gap 3.10 m, 3.05 m with the intruder, against 1 m required) |
| Compound sphere proxies | In progress (bodies are treated as their bounding spheres today) |
| A01 with real JetSelect-driven drone bodies | **Passes**, baseline and crossing: rigid bodies moved by JetSelect nozzle forces, same checker (30 of 30 at 54.9 s, 3.10 m between agents and 3.05 m with the intruder, peak 1.8 m/s², no saturation). Build with `-DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON`; see [examples/jetselect](examples/jetselect/README.md) |
| A02 weak member (agent 107 at 0.5 m/s²) | **Passes**, baseline and crossing: it selects 7.7 m/s against 13.3, starts slowing 104 m out against 87 m, arrives at 97.9 s (150 s allowed) while the other 29 are in by 56.2 s; minimum swept gap 3.11 m. The fixture's intruder never comes nearer than 4.7 m to the weak member's own path, so its own avoidance of the vessel is not exercised |
| A03 encounters | **Passes**: head-on, ballistic second body and both axis permutations pass clear by 4.5 m to 4.7 m and arrive within 0.13 s of an unobstructed flight, identically when repeated and when the input is shuffled; the unavoidable ±5 m pair reports the conflict on its first decision with a bounded order |
| A04 membership and moving home | **Passes** on a mission of the reference host's making (the brief gives no numbers): six escorts on a moving leader, four sent to a moving target, a same-tick exchange, a target velocity change, recall, a second swarm through the formation. One order per agent per tick, 3.20 m minimum swept gap, 5.5 m between the swarms, home held at the leader's 6 m/s |
| A05 replay and bad inputs | **Passes**: save at 12 s and replay, shuffled input, 24/60/144 Hz are identical tick for tick; a reference origin moved by (1e5, −2e5, 3e4) m changes relative paths by 3e-8 m; bad inputs are rejected with Memory intact or committed with finite orders |
| Benchmark at 30, 84 and 256 agents | Measured, no allocation in `step()`. Median per step, sparse / crowded: 0.42 / 0.54 ms at 30, 3.1 / 5.0 ms at 84, 28 / 47 ms at 256; the provisional 2 ms p95 at 84 agents is missed (3.9 ms and 14.6 ms), and in the crowded scene from 86 agents up a few late members do not reach their berths. See [docs/benchmark.md](docs/benchmark.md) |
| Unreal boundary, CI, MSVC | CI passes on GCC, Clang, AppleClang and MSVC (library, tests, examples), plus Clang sanitizers, the JetSelect example and the engine-free Unreal boundary. The engine-facing Unreal sketch has not been compiled here against Unreal; an integrator reports the core module building and linking under Unreal 5.9 with MSVC. See [unreal/README.md](unreal/README.md) |
| User documentation (API tour, tuning, limitations) | In progress |
| Release B (rendezvous, assignment) and C (assembly adapter) | Not started |

Linux only so far: GCC 13 and Clang 18.

## Build and test

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
ctest --test-dir build --parallel 4
```

The tests use Catch2 (an installed copy, or downloaded). `-DFLIGHTWEAVE_BUILD_TESTS=OFF` builds
without it.

## Fly the 30-drone scene

```sh
build/examples/flightweave_school --crossing --trace out/school.csv
python3 tools/plot_trace.py out/school.csv out/school.svg
```

The example creates `out/` (any missing directory of a file it writes).
`flightweave_school --case a02` (and `a03`, `a04`, `a05`) flies an acceptance case with all
its runs and assertions; `--help` lists the other options. The run is headless; it prints a
summary and exits nonzero if an acceptance assertion fails.

## Use it

In a CMake project, `add_subdirectory` this repository and link `flightweave::flightweave`.
Include `flightweave/flightweave.h`. Each coordination tick, build one `Snapshot` of every agent,
group and contact in the region and call `step`; hand each `Guidance` to that drone's pilot.
`flightweave::reference()` in `pilot.h` defines exactly what an order means, including what to do
when it expires.

## Where to look

- [docs/brief/](docs/brief): the developer brief, integration contract and acceptance tests
- [docs/design.md](docs/design.md): the design record, with measured results and known risks
- [core/include/flightweave/](core/include/flightweave): the public headers, documented field by field

Found a problem? Please open an issue with the command, seed and tick.

The licence is not decided yet.
