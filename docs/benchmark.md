# Benchmark: what one `flightweave::step` costs

[Design](design.md) · [Acceptance](brief/Acceptance.md) ("Evidence to deliver", last bullet)

This is a measurement, not a release gate. Every figure in milliseconds was taken on the core
after the speed-up that does not change any result ([below](#the-speed-up)); the "before"
figures are the core just before it (`3e87d9a`), flying the same flights.

**Result in one paragraph.** The provisional target is a p95 of 2 ms or less for 84 agents at
20 Hz on one core. It is **met when the agents hardly interact** (0.70 ms p95 with GCC, 0.76 ms
with Clang; it was 4.2 ms and 3.2 ms) and **missed when 84 agents cross through one another**
(4.6 ms and 4.2 ms; it was 15.4 ms and 12.5 ms). In that flight 18 % of the ticks are above 2 ms,
all of them in and around the crossing; the median tick is 0.84 ms. 30 agents are inside the
target in both scenes. 256 agents cost 4.2 ms to 6.9 ms median and 4.5 ms to 21.7 ms p95 with GCC,
so every tick of both 256-agent runs now fits the 50 ms coordination period by the
smallest-of-three rule. Single samples can exceed it: the largest was 33.5 ms (Clang 35.2 ms) in the
runs of the tables and 69.7 ms in one of nine later runs ([Results](#results)). `step()` made no heap allocation on any tick of any run.
No decision changed: 35 flights are pinned by hash. What is left of the crowded 84-agent miss is the
real work of the crossing, and nothing that leaves the results alone was found that would remove
it ([What is left](#what-is-left)).

**What on this page was measured when.** All timing, memory and outcome tables, the profile, the
split of crowded 84 and the experiment with compiler flags: on the present core, with nothing else
running on the machine. Not repeated: the agent counts under
[Failure](#failure-found-agents-stranded-inside-their-own-formation). They are outcomes, not times,
and the speed-up changes none.

**An earlier change of outcome.** Between the first merged core and the one after the review
fixes, crowded 256 went from 6 stranded agents to 11. That was traced to one commit, "candidates:
limit the speed first and shorten to the attainable acceleration second", which corrects which
accelerations a candidate may use at the speed cap; nothing in it is about berths. Who strands in
that scene depends on who is delayed in the crossing, and a small change in the candidates moves
that. All agents of all six cases arrive now (design record 4.3 "Round taken berths", 4.9
"Stand-off").

## What is measured

`bench/benchmark.cpp` builds `flightweave_benchmark`. Each case is a whole scenario flown
by the reference host (`host/`: 60 Hz physics, 20 Hz coordination, reference pilots,
acceleration-limited bodies), so the states `step()` sees are ones a flight really reaches.
The clock (`std::chrono::steady_clock`) is read immediately before and immediately after
the call to `flightweave::step`, inside the benchmark's own `Coordinator`. Snapshot
building, pilots, physics, recording, hashing, the clearance check and all output are
outside the two readings.

- **Time per step.** One sample per coordination tick. Every scenario is flown three times;
  the runs are deterministic (the final state hashes are compared and were identical), so
  tick k does the same work each time, and the time reported for tick k is the smallest of
  its three samples. Median, p95 (nearest rank), p99 and max are taken over the ticks of
  one run. This removes most of what the rest of the machine adds; it does not flatter the
  work itself. The largest single sample of any repeat is listed beside it, unfiltered.
- **Heap allocations inside `step()`.** The binary replaces the global `operator new`
  (all forms) with a counting one; a flag set only while `step()` runs attributes them.
  Reported for the first tick and for all later ticks of all repeats.
- **Memory.** What the core needs: `workspace_bytes(limits)` for the Workspace, two
  `Memory` objects (previous and next), and the `Guidance` output array. Process peak RSS
  (`VmHWM`, restarted per case through `/proc/self/clear_refs`) is given twice: with the
  host's full recording of the flight (needed to judge the outcome), and from a `--lean`
  run that records nothing.
- **Outcome.** The first repeat is recorded and judged by the host's independent swept
  clearance checker and acceptance evaluation, unchanged: arrivals, minimum swept surface
  gap and who was involved, status counts of the orders issued, blocked and waiting time.
  A fast run that is broken shows as such.
- **Work counters.** `Result::pair_checks` and `Result::candidates_evaluated` per tick,
  and the share of guided agents whose order names a limiting body.

Exit status of the tool: 0 when every case ran with no rejected tick, no allocation inside
`step()` after the first tick and identical repeats; acceptance failures of a scenario are
printed and do not change it. `ctest -L benchmark` runs the smallest case once
(`benchmark.smoke`) and asserts those invariants, not any timing.

## The scenes

Defined in `bench/scenarios.cpp` from the agent count alone: no file, no random numbers.
Every body is the school.json drone (radius 3.3 m, 14 m/s, 2 m/s² acceleration and
braking), starts at rest, and must end within 1 m of its finish below 0.15 m/s for 2 s.
Required surface gap 1 m. Default `Config` and styles.

**sparse(n).** Transit in flights. ceil(n / 6) flights of six, each a 3 × 2 lattice
(X × Z) at 14 m pitch, the flights on a grid of 80 m (X) by 60 m (Z) with ceil(√flights)
columns. Every agent flies 500 m along +Y to its own berth; all are members of one School
group, as in A01. No obstacle, no traffic. Bodies of different flights start at least 46 m
apart (centres), so an agent only ever has the five others of its flight near it. Ends at
90 s at the latest.

**crowded(n).** Two teams fly through one another inside a gate of four obstacles. Team A
(the first ceil(n / 2) agents, ids 1001.., one School group) flies along +Y; team B (the
rest, ids 2001.., ungrouped, fixed destinations) flies along +X. Each team is a column at
12 m pitch, two layers in Z (z = ±6 m), 3 wide up to 128 agents and 4 wide above, centred
200 m short of the origin and bound for the mirror image 200 m beyond it. Both columns
reach the origin at the same time in the same two layers. Four obstacle spheres of radius
14 m stand at (±30, ±30, 0): the lanes between them are 32 m wide between surfaces; a
3-wide column is 30.6 m across, a 4-wide one 42.6 m. Ends at 180 s at the latest.

How crowded "crowded" is, measured: at the worst tick 93 % (30), 99 % (84) and 87 % (256)
of the agents have an order that names a limiting body, and more than half of them do for
about 20 s of each flight (386, 404 and 424 ticks). In the sparse scenes no order ever
names one.

## Machine and build

| | |
|---|---|
| CPU | Intel(R) Xeon(R) Processor @ 2.30GHz (`/proc/cpuinfo` model name; it gives no model number), 4 logical processors, 1 thread per core, 2300.000 MHz. A KVM guest: caches as reported by the guest are L1d 48 KiB, L2 2 MiB per core |
| OS | Linux 6.18.44 x86-64 |
| Compilers | g++ 13.3.0 (Ubuntu 13.3.0-6ubuntu2~24.04.2); clang++ 18.1.3 (Ubuntu) |
| Flags (core) | `-O3 -DNDEBUG -std=c++20 -fno-exceptions -fno-rtti -ffp-contract=off` plus the project warnings; no `-march`, no LTO |
| Capacity | `FLIGHTWEAVE_MAX_AGENTS` 256, `FLIGHTWEAVE_MAX_GROUPS` 32, `sizeof(Memory)` 261,168 bytes when these were measured, 367,672 with `memory_version` 7, 371,768 with 8, 384,056 since 9 |
| Threads | one, pinned with `taskset -c 1` |

It is a shared virtual machine, not a desktop core. The tables below are from the two
binaries run one after the other with nothing else started beside them; the
smallest-of-three rule is what keeps the rest of the machine out of the tables, and the
"largest sample" column shows what it did to single samples. It does not always succeed,
so the 30- and 84-agent cases were repeated alone straight afterwards and are given
beneath the GCC table. In the first measurement of this page an attempt that ran the GCC
and Clang binaries at the same time beside two profiling runs gave p95 figures up to 40 %
higher and was discarded.

Commands, from the repository root:

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFLIGHTWEAVE_BUILD_BENCHMARKS=ON
    cmake --build build
    taskset -c 1 ./build/bench/flightweave_benchmark --repeat 3

    CXX=clang++ cmake -S . -B build-clang -G Ninja -DCMAKE_BUILD_TYPE=Release -DFLIGHTWEAVE_BUILD_BENCHMARKS=ON
    cmake --build build-clang
    taskset -c 1 ./build-clang/bench/flightweave_benchmark --repeat 3

    taskset -c 1 ./build/bench/flightweave_benchmark --repeat 1 --lean      # peak RSS without the recording

Other options: `--agents N[,N...]`, `--case sparse|crowded|all`, `--csv PREFIX` (per-tick
samples), `--trace PREFIX` (the judged run as a host trace for `tools/plot_trace.py`),
`--verbose`, `--help`. The whole default run takes
about a minute and a half.

## Results

Time of one `flightweave::step`, milliseconds. "Largest sample" is the largest single
sample of all three repeats.

**GCC 13.3.0**

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() | pair checks / tick mean (max) | candidates / tick mean (max) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.131 | 0.154 | 0.160 | 0.174 | 0.131 | 0.251 | 0 | 0 (0) | 31 (60) |
| sparse | 84 | 1081 | 0.642 | 0.702 | 0.769 | 0.785 | 0.633 | 1.115 | 0 | 0 (0) | 87 (168) |
| sparse | 256 | 1082 | 4.206 | 4.489 | 5.851 | 5.964 | 4.223 | 9.642 | 0 | 0 (0) | 265 (512) |
| crowded | 30 | 966 | 0.165 | 1.139 | 1.343 | 1.429 | 0.316 | 1.431 | 0 | 245 (2424) | 107 (533) |
| crowded | 84 | 1191 | 0.838 | 4.624 | 5.086 | 5.268 | 1.374 | 7.463 | 0 | 659 (5694) | 312 (1648) |
| crowded | 256 | 1496 | 6.929 | 21.718 | 23.030 | 23.338 | 9.756 | 33.533 | 0 | 3002 (17714) | 1108 (3952) |

**Clang 18.1.3** (same ticks, same work counters, same final state hashes as GCC in all six
cases)

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.132 | 0.185 | 0.193 | 0.202 | 0.136 | 0.358 | 0 |
| sparse | 84 | 1081 | 0.625 | 0.762 | 0.784 | 0.804 | 0.629 | 1.087 | 0 |
| sparse | 256 | 1082 | 4.156 | 4.550 | 5.287 | 5.444 | 4.181 | 7.577 | 0 |
| crowded | 30 | 966 | 0.166 | 1.060 | 1.237 | 1.330 | 0.308 | 2.220 | 0 |
| crowded | 84 | 1191 | 0.813 | 4.216 | 4.465 | 4.627 | 1.295 | 5.942 | 0 |
| crowded | 256 | 1496 | 7.178 | 21.347 | 23.302 | 26.797 | 10.119 | 35.230 | 0 |

The 84-agent cases again, `--lean`, straight after the two full runs: GCC 0.639 ms median and
0.699 ms p95 sparse, 0.816 ms and 4.594 ms crowded; Clang 0.629 ms and 0.763 ms, 0.814 ms and
4.201 ms. Between builds and runs of one day the crowded p95 moved by about 2 %; one Clang run in
several gave a sparse p95 of 0.90 ms.

**Single samples on crowded 256, looked at again.** The tables were flown three more times with each
compiler, and crowded 256 alone three times more with GCC at five repeats, pinned, nothing else
started. The 84-agent p95 came out at 0.705 ms to 0.753 ms sparse and 4.604 ms to 4.619 ms crowded
(GCC), 0.737 ms to 0.754 ms and 4.173 ms to 4.219 ms (Clang). The largest single sample of crowded
256 moved much more: 39.4, 25.4, 69.7, 37.6, 49.4 and 27.3 ms with GCC, 38.2, 37.9 and 38.4 ms with
Clang. So **at least one sample was over the 50 ms period**. The largest smallest-of-repeats tick was
26.6 ms in that run and at most 23.7 ms in the other eight, for the same work. Where the samples were
kept, the slow ones are neighbouring ticks that all take 1.6 to 2 times as long as in another
repeat. A loop of fixed arithmetic of 10 ms, without the library, was stretched on the same core as
well, to 15.3 ms at most in 150 s. That points to the shared machine, but 69.7 ms is more than the
loop showed, and its cause was not traced.

A "pair check" is a pair of paths that was *swept*. Most pairs are shown clear without a sweep and
are not counted since the speed-up, which is why the sparse scenes have none.

**Before the speed-up**, the same flights (median / p95 / p99 / max; sparse and crowded 256 with
`--lean`):

| case | agents | GCC | Clang | pair checks / tick mean (max) |
|---|---:|---|---|---:|
| sparse | 30 | 0.460 / 0.572 / 0.745 / 0.760 | 0.381 / 0.440 / 0.640 / 0.656 | 1829 (4350) |
| sparse | 84 | 3.385 / 4.212 / 5.584 / 5.722 | 2.741 / 3.235 / 4.756 / 4.863 | 14682 (34860) |
| sparse | 256 | 30.202 / 38.659 / 50.251 / 51.364 | 24.250 / 29.458 / 43.469 / 44.249 | 137434 (326400) |
| crowded | 30 | 0.590 / 2.773 / 3.211 / 3.309 | 0.460 / 2.307 / 2.649 / 2.747 | 4288 (16140) |
| crowded | 84 | 4.693 / 15.385 / 16.203 / 16.864 | 3.608 / 12.508 / 13.263 / 13.735 | 29984 (85529) |
| crowded | 256 | 50.868 / 94.069 / 96.789 / 99.485 | 42.548 / 76.629 / 78.476 / 81.569 | 295986 (503121) |

**Allocations.** `operator new` was called 0 times inside `step()`, on the first tick and
on every later tick of every repeat, in all cases and with both compilers. (The host
around it allocates: 7,763 to 28,844 calls per recorded run.)

**Memory.** Bytes the core needs, and process peak RSS in kB (GCC).

| case | agents | Workspace | Memory (each of 2) | orders | core total | peak RSS, host recording the flight | peak RSS, `--lean` |
|---|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 97,024 | 261,168 | 11,280 | 630,640 | 32,536 | 5,020 |
| sparse | 84 | 262,912 | 261,168 | 31,584 | 816,832 | 81,524 | 5,408 |
| sparse | 256 | 791,296 | 261,168 | 96,256 | 1,409,888 | 236,528 | 6,192 |
| crowded | 30 | 98,560 | 261,168 | 11,280 | 632,176 | 30,056 | 5,152 |
| crowded | 84 | 264,448 | 261,168 | 31,584 | 818,368 | 89,400 | 5,496 |
| crowded | 256 | 792,832 | 261,168 | 96,256 | 1,411,424 | 324,720 | 6,408 |

The core's own footprint is fixed by the capacities: 0.6 MB to 1.4 MB. `Memory` does not
shrink with the agent count (it is sized for `FLIGHTWEAVE_MAX_AGENTS`). The large RSS
figures are the host's recording of every physics tick, not the library.

**Outcome** of the judged run, on the present code (identical for both
compilers; state hashes: sparse `313f84e0d11f2c2d`, `37fbf5ad18b2ce1a`, `dafdafaf33a68630`;
crowded `92496b7c94fddfb6`, `36be225ab97fee01`, `7b8ddd31ed65078f`).

| case | agents | result | arrived | simulated s | min swept gap m | between | rejected ticks | blocked agent-s | waiting agent-s | statuses (agent-ticks) |
|---|---:|---|---:|---:|---:|---|---:|---:|---:|---|
| sparse | 30 | pass | 30 / 30 | 53.93 | 3.793 | 1009 and agent 1010 at 27.35 s | 0 | 0.00 | 0.00 | valid 32370 |
| sparse | 84 | pass | 84 / 84 | 54.05 | 3.793 | 1009 and agent 1010 at 27.35 s | 0 | 0.00 | 0.00 | valid 90804 |
| sparse | 256 | pass | 256 / 256 | 54.07 | 3.687 | 1123 and agent 1124 at 24.65 s | 0 | 0.00 | 0.00 | valid 276992 |
| crowded | 30 | pass | 30 / 30 | 48.28 | 3.281 | 2001 and agent 2003 at 18.83 s | 0 | 0.00 | 0.00 | valid 28980 |
| crowded | 84 | pass | 84 / 84 | 59.53 | 2.793 | 2032 and agent 2034 at 19.52 s | 0 | 0.00 | 0.00 | valid 100044 |
| crowded | 256 | pass | 256 / 256 | 74.78 | 1.806 | 1005 and agent 1011 at 14.25 s | 0 | 0.00 | 14.05 | valid 382695, waiting 281 |

No case came under the required 1 m; no order was `UnavoidableConflict`; no tick was
rejected. Peak speed at most 13.3 m/s and peak acceleration 1.8 m/s² in every case.

## Reading

**The target.** Against "p95 ≤ 2 ms for 84 agents": sparse 0.702 ms (GCC) / 0.762 ms (Clang), met
with every tick under 0.81 ms. Crowded 4.624 ms / 4.216 ms, **missed by a factor of 2.3 and
2.1**. The 404 ticks in which more than half the agents are limited have a median of 2.2 ms and a
maximum of 5.3 ms (GCC); the other 787 ticks have a median of 0.83 ms. 213 of the 1191 ticks are
above 2 ms (Clang: 204). The p95 lands inside the crossing because the crossing lasts about 20 s of
a 60 s flight.

**Cost still grows with n² in the open, from a much lower floor.** From 30 to 84 to 256 agents the
sparse median grows 4.9 times and then 6.6 times; before it was 7.4 and 8.9. At 256 agents it is
4.2 ms for 65,280 ordered pairs, 64 ns a pair for everything: listing the body, its gaps, look-ahead
and passing side, and the two tests that show it clear.

**Crowding adds candidates on top.** The worst crowded-84 tick has 1,648 candidates (19.6 per
agent). Each is tested against the bodies the culls have left; about nine in ten of those tests
show the pair clear, and the rest are sweeps whose result is used.

**Where the time goes inside `step()`.** `perf` is not available on this machine. The attribution is
from a sampling profiler (a timer signal every millisecond that records the call stack) on a
`-O3 -g -fno-omit-frame-pointer` build with GCC. Share of the samples inside `step()`, callees
included; rows overlap where one function calls another:

| what | sparse 84 | crowded 84 | sparse 256 | crowded 256 |
|---|---:|---:|---:|---:|
| `select`, all of it | 79 % | 85 % | 82 % | 77 % |
| tests that a pair is clear without a sweep (`surely_clear_of`) | 26 % | 34 % | 32 % | 36 % |
| sweeps (`pair_sweep`) | 0 % | 11 % | 0 % | 9 % |
| listing the bodies (`list_bodies`) | 20 % | 9 % | 28 % | 10 % |
| `generate_candidates` | 17 % | 9 % | 8 % | 4 % |
| `preferred_velocity` (flock terms, route, berths) | 12 % | 10 % | 13 % | 18 % |

In the crossing itself the sweeps are 23 % of `step()` and the tests 33 %. Before the speed-up the
sweeps were 81 % to 88 % of `step()` in every case (`gprof`, on an earlier core).

## The speed-up

Six commits, `8de05db` to `6e8c43c`. The first pins the results of 35 flights of the core as it was,
before anything was changed: a hash each of the state trajectory, of every order and of every
decision (`tests/state_hashes.cpp`; the acceptance scenes, sparse and crowded at 30, 84 and 256
agents, and flights with compound proxies, uncertain contacts, routes, moving frames, latency and
mixed abilities). `ctest -L state_hashes` flies them. After each step all hashes were the same on
both compilers and the whole suite passed. p95 in ms, as measured at each step:

| step | sparse 84, GCC | Clang | crowded 84, GCC | Clang |
|---|---:|---:|---:|---:|
| before | 4.21 | 3.24 | 15.39 | 12.51 |
| a pair that is certainly clear is not swept (`core/src/bounds.h`) | 0.93 | 0.82 | 5.21 | 4.96 |
| no second sweep for a candidate already beaten | 0.88 | 0.81 | 5.07 | 4.87 |
| a tighter bound: one chord is enough for most clear pairs | 0.87 | 0.81 | 4.77 | 4.25 |
| the share of a pair worked out once for bodies alike | 0.77 | 0.77 | 4.68 | 4.26 |
| `give_way` looks only at the bodies that may be given way to | 0.72 | 0.75 | 4.63 | 4.18 |

The first step is most of it. Every path is sampled once at 11 common instants. The chord between
two samples, with a proven bound on how far the path can be off it, shows for most pairs that the
sweep would report them clear, and nothing is ever read of a clear sweep but that. The derivation is
in `bounds.h`. A build with `-DFLIGHTWEAVE_VERIFY_BOUNDS` sweeps every such pair all the same and
aborts if the sweep disagrees; the suite passes on it and CI is set up to run it.

**Tried and left out**, because each was worth less than about 5 %:

- link-time optimisation: 2 % to 3 % of the crowded p95 on the present core. With
  `-march=haswell -mno-fma` besides, 1 % to 4 %. Both are open to whoever builds the library:
  `-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON`, and the pinned hashes were the same with both together.
  (FMA instructions change the last bits and with them the flights; `-ffp-contract=off` keeps them
  out.)
- testing all bodies of an agent in one loop over compact arrays: 2 % (GCC) and 6 % (Clang) of
  the crowded p95, 3 % slower in the sparse scene, 200 lines and 22 kB of stack.
- a uniform grid: it would save the listing and the first tests of far bodies, which is most of a
  sparse tick at 256 agents and little of a crowded one. Not needed for the target in the sparse
  scene and no help in the crowded one. Not built.

## What is left

The crowded 84-agent target is not reached by doing the same work faster: the crossing would have to
become more than twice as fast again. What remains changes decisions, so it would need the
acceptance cases and the crowded schools judged again, over several agent counts and shifts. **None
of it is done.** Where a figure is given it is from one experiment on an early version of this
speed-up, whose crowded-84 p95 was 5.1 ms, or it is an estimate.

- *Decide for half of the agents each tick* (each agent at 10 Hz, on alternate ticks). Estimated
  2.5 ms to 3 ms. The others keep flying certified plans; reactions come up to 50 ms later.
- *A ceiling on the candidates*, per agent or for the whole tick, or stopping at the first candidate
  that is clear. The only one of these that could bound the worst tick. Not measured. An agent that
  runs out of its share would take a worse manoeuvre than it could have had.
- *Fewer candidate directions.* Without the eight corner directions 4.8 ms, and the smallest gap of
  that one flight fell to 1.5 m; without the axis directions as well nothing more was gained.
- *A shorter look-ahead* (`Selection::anticipation_min` 3 s instead of 4 s): 5.0 ms.
- *A coarser `Safety::sweep_tolerance`*: almost nothing.
- *Only the nearest k neighbours*: ruled out by the design, because a body left out is a body that
  nothing is promised about.
- *Several threads*: agents decide one after the other, each against the plans already published in
  this tick, and the clearance guarantee rests on that order. It cannot be split without changing
  the algorithm.

## Failure found: agents stranded inside their own formation

**Fixed for most flights, not for all.** Three changes answer it. On its final leg an agent
whose straight line to its berth is closed by berths that are taken, or will be before it
gets there, is led round them (design record 4.3, "Round taken berths"). Of two stalled
agents that shut each other in, one backs out for the other (4.9, "Stand-off"). And a pair
that had come to rest exactly at the certified gap can part again (4.7, check I).

**One flight says little here.** The crossing is chaotic: with the start moved by a
millimetre other agents are delayed in it, and others strand or none. So the scene was flown
at nine agent counts and eight shifts each (0, ±1 mm, ±1 cm, ±10 cm and +50 cm; the columns
start that much further out and their berths lie that much further on), GCC, on the core
before any of this and on the present one:

| Agents | Flights with every agent on its berth, before | Now | Agents stranded in the eight flights, before | Now | Smallest swept gap now |
|---:|---:|---:|---:|---:|---:|
| 86 | 2 of 8 | 6 of 8 | 14 | 3 | 1.540 m |
| 88 | 0 of 8 | 8 of 8 | 16 | 0 | 2.729 m |
| 96 | not flown | 8 of 8 | | 0 | 2.735 m |
| 120 | 1 of 8 | 8 of 8 | 17 | 0 | 2.090 m |
| 140 | not flown | 7 of 8 | | 2 | 1.689 m |
| 160 | not flown | 6 of 8 | | 5 | 1.584 m |
| 200 | 1 of 8 | 8 of 8 | 33 | 0 | 1.943 m |
| 240 | not flown | 6 of 8 | | 3 | 1.510 m |
| 256 | 0 of 8 | 8 of 8 | 58 | 0 | 1.510 m |
| all | 4 of 40 | 65 of 72 | 138 | 13 | 1.510 m |

Eight of eight is what was flown, not a guarantee for that count: a rate of one flight in
twenty would often not show in eight. With the route alone it was 60 of 72 flights and 27
agents. With the stand-off as it was first written, before an agent gave up and before the
retreat had an end (4.9), it was 66 flights and 9 agents. So this scene is not better for the
later change, and by these figures slightly worse: one flight in 72, and four of the 13 agents
are in one flight (160 at -1 mm). Whether that is a cost or chance 72 flights do not tell. Of
the flights that arrive in full the last agent is in between 56.6 s and 110.0 s.

**What still strands** (seven flights: 86 at -1 cm and +50 cm, 140 and 240 unshifted, 160 at
-1 mm, 160 and 240 at +1 cm) is an agent, or a few, shut in between berths that are *held*. Nothing can fly
between two held berths of this lattice, holders do not move for it, and so no route of its
own gets it out. All 13 agents kept their clearance, were `Blocked` with `host_assist` and the
agent in their way named, and had stopped: none flew as much as 0.2 m in the last 30 s.
(An earlier version of this page said that of the nine of its time. It was wrong for one:
agent 1091 of crowded-240 was still flown to and fro beside its berth, 25 m in those 30 s.
`crowded.honest_*` looks at it now.) The host's remedy is
flown: `fwhost::BerthExchange` (`host/include/flightweave_host/reassign.h`) gives a blocked
agent the berth of the holder in its way and sends that holder on. With it every agent of
all seven flights arrives:

| Flight | Last arrival | Blocked agents helped | Berths reassigned | Smallest swept gap |
|---|---:|---:|---:|---:|
| 86, -1 cm | 71.43 s | 1 | 2 | 2.762 m |
| 86, +50 cm | 111.87 s | 2 | 8 | 1.540 m |
| 140 | 93.58 s | 1 | 5 | 1.689 m |
| 160, -1 mm | 97.17 s | 3 | 14 | 1.576 m |
| 160, +1 cm | 94.00 s | 2 | 7 | 1.643 m |
| 240 | 127.27 s | 1 | 4 | 1.548 m |
| 240, +1 cm | 88.10 s | 1 | 4 | 1.511 m |

The unshifted flights, which are the ones `flightweave_benchmark` flies:

| Agents | Before | Now | Last arrival | Smallest swept gap | State hash |
|---:|---|---|---:|---:|---|
| 86 | 84 of 86 | 86 of 86 | 59.42 s | 2.894 m | `9698a31a7fdeae25` |
| 88 | 85 of 88 | 88 of 88 | 61.68 s | 2.874 m | `5c1ec80d5fa47800` |
| 120 | 117 of 120 | 120 of 120 | 60.27 s | 2.919 m | `c8a02005369a1c49` |
| 200 | 197 of 200 | 200 of 200 | 59.58 s | 2.400 m | `2fba5386589f05ed` |
| 256 | 245 of 256 | 256 of 256 | 74.78 s | 1.806 m | `7b8ddd31ed65078f` |

No order of these five flights is `Blocked`; between 0 and 14.05 agent-seconds are spent
`Waiting`.

    ctest --test-dir build -L crowded            # fifteen pinned flights, seven of them labelled slow
    ./build/tests/flightweave_crowded_flight 86 --honest --shift -0.01
    ./build/tests/flightweave_crowded_flight 86 --exchange --shift -0.01

What follows is the failure **as it was found and measured before the fix**, kept as the
record of it. In crowded-256,
11 of 256 agents never arrived. There is no clearance violation (minimum 1.924 m) and no
`UnavoidableConflict`; the agents stop, go `Waiting`, flip side, and end `Blocked` with
`host_assist` for the rest of the 180 s (1199.10 agent-seconds blocked). Verbatim, at the
head before the fix (the tool prints the first eight failures and counts the rest):

    outcome          FAIL: arrived 245 of 256; min swept gap 1.924 m (agent 1005, agent 1011, t=14.30 s), required 1.00 m
                     agent-agent 1.924 m (agent 1005, agent 1011, t=14.30 s); obstacle 3.197 m (agent 1067, obstacle 1, t=23.86 s)
                     blocked 1199.10 agent-s, waiting 254.60 agent-s, host assist asked on 23982 agent-ticks, peak speed 13.300 m/s, peak acceleration 1.8000 m/s^2; state hash f98b0a9038990eca
      FAILED arrival: agent 1005 did not finish: 164.370 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1011 did not finish: 106.145 m from its finish at 0.003 m/s when the run ended
      FAILED arrival: agent 1033 did not finish: 57.345 m from its finish at 0.006 m/s when the run ended
      FAILED arrival: agent 1051 did not finish: 35.164 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1061 did not finish: 46.940 m from its finish at 0.004 m/s when the run ended
      FAILED arrival: agent 1075 did not finish: 3.004 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1076 did not finish: 4.942 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1086 did not finish: 6.424 m from its finish at 0.000 m/s when the run ended
      ... and 3 more failures
      first Blocked order: agent 2124 at 55.35 s (reason stalled, limited by agent 2123)

The three not listed are agents 1091 (7.980 m from its finish), 1116 (5.703 m) and 2124
(20.593 m). Ten of the eleven are members of team A, the School group, stopped inside or
just behind the block of berths. The eleventh, 2124, is of team B, which has no group and
fixed destinations: it stops 20.6 m short behind its parked team mate 2123 and is `Blocked`
from 55.35 s to the end. A stranded agent outside the school was not seen before the
present core; it was not traced.

This scene stranded 6 on the first merged core and 3 on an intermediate one. The step from
3 to 11 came with one commit that corrects the candidates at the speed cap (see the
comparison at the top of the page). It is the same failure in more places, not a new one:
no clearance is lost and every stranded agent reports `Blocked` and asks for help.

The first measurement of this scene (7 of 256 stranded, 805.85 agent-seconds blocked) ended
"first Blocked order: agent 1087 at 56.30 s (reason stalled, limited by nothing
4294967295)". That was a defect of its own and is fixed: a stalled order named only what
the manoeuvre it had chosen comes close to, and an agent standing still comes close to
nothing, so the stall ladder had nothing to sidestep or flip against. A stalled order now
names what its preferred manoeuvre runs into (design record 4.9). In crowded-86, -130 and
-256 no `Waiting` or `Blocked` order is without a limiter any more, one more agent of the
256 arrives, and the stranding is otherwise as it was.

**Smallest reproduction found** (about 25 s of wall time; the scene is built from the
count alone, its `seed` field is 20260 and nothing reads it):

    mkdir -p out
    ./build/bench/flightweave_benchmark --agents 86 --case crowded --repeat 1 --trace out/bench-
    python3 tools/plot_trace.py out/bench-crowded-86.csv out/bench-crowded-86.svg      # optional

    outcome          FAIL: arrived 84 of 86; min swept gap 2.894 m (agent 2008, agent 2010, t=13.95 s), required 1.00 m
      FAILED arrival: agent 1010 did not finish: 33.804 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1028 did not finish: 6.301 m from its finish at 0.000 m/s when the run ended
      first Blocked order: agent 1028 at 61.80 s (reason stalled, limited by agent 1030)
      STRANDED agent 1010 ended at (-2.37, 196.39, 3.28), 33.804 m from its finish, 0.000 m/s; last order: status blocked, reason stalled, phase yield, limited by agent 1027; blocked 100.05 s, waiting 27.50 s in all
      STRANDED agent 1028 ended at (2.89, 192.09, 11.26), 6.301 m from its finish, 0.000 m/s; last order: status blocked, reason stalled, phase yield, limited by agent 1030; blocked 118.20 s, waiting 17.25 s in all

What the trace shows there. Agent 1010's berth is (0, 230, 6), three ranks ahead of where
it ends; the crossing delayed it, and when it gets there the ranks between it and its berth
(y = 206 and 218) are already occupied at 12 m pitch. It flies straight at its berth, into
the back of the parked block, and stops at (−2.4, 196.4, 3.3) with 3.27 m of surface gap to
the parked agent 1027. That spot is 4.3 m from the berth of agent 1028, (0, 194, 6), which
therefore cannot be entered; 1028 stops 6.3 m short. Both then run the stall ladder (1028
waiting from 42.6 s and blocked from 61.8 s; 1010 waiting from 48.5 s, flipping side at
58.0 s and blocked from 65.0 s) and neither moves more than half a metre afterwards: 1028
not at all, 1010 by 0.42 m, creeping forward and running the ladder once more from 127.3 s.
Neither backs out, and nothing
routes a late member round the block of occupied berths instead of through it. A gap
between two parked neighbours at 12 m pitch is 5.4 m, less than the 8.6 m a body needs to
pass with 1 m on each side; the diagonal openings (1.89 m of clearance at the centre of
four berths) are not found.

Agent counts tried in the crowded scene, one run each, in the first measurement: 30 and 84
pass (the tables), 90 and 92 pass, 86, 88, 96, 128, 130, 160, 200 and 256 fail the same way
with 2 to 9 agents stranded. It is not a matter of the 4-wide column fitting the lane: 86 to 128 fly 3 wide.
Whether a given count strands anybody depends on who is delayed in the crossing. Flown
again on the merged code: 30, 84, 90 and 92 pass; 86 and 88 strand 2, 96, 128, 130 and 200
strand 3, 256 strands 6 and 160 strands 9. Flown again on the present code: 30, 84, 90 and 92
pass; 86 strands 2; 88, 96, 128, 130 and 200 strand 3; 160 strands 9 and 256 strands 11.
The smallest swept gap of any of these flights is 1.862 m (200 agents).

**Why the stall ladder does not get them out** (traced tick by tick in crowded-86 with the
host's debug records). Agent 1010 comes to rest in a pocket that is closed on every side
it can use: the parked rank ahead of it at 12 m pitch, a parked member below, and agent
1028 hovering above it, itself waiting for the berth that 1010 is keeping it out of.
Every candidate that moves either fails check N (flying on is predicted inside the
required gap) against one of them or costs more than standing still. The ladder's sidestep adds 0.3 of cruise speed across an
unchanged preference that still points through the block at the berth, and its flip
changes a passing side where there is no way past on either; neither proposes backing out
along the way the agent came, and nothing plans a way round the block. In the larger
scenes whole front ranks stop behind the rear face of a parked block 180 m deep. So this
is a missing behaviour (a route to a berth round occupied berths), not a threshold. What
a host can do about it today is on its own side of the boundary: slots are the host's to
assign, the stranded agents ask for it (`Blocked`, `host_assist`), and a late member
given a free berth at the back of the block has nothing parked in its way. That was not
flown then. Both are done now: the route is section 4.3 of the design record, and the
exchange of berths is flown at the top of this section.

## Limits of this benchmark

- One machine, and a shared virtual one; absolute figures will differ on a desktop core.
  The ratios (n², ns per pair check, share of the sweep) should not.
- Two synthetic scenes. Both use the default `Config`, one body size, no proxies, no
  traffic contacts, no corridors or waypoints; none of those code paths is timed.
- The per-tick minimum over three repeats hides the machine's jitter by design; a host
  budgeting for worst cases should read the "largest sample" column as well.
- The `gprof` build is instrumented (`-pg` adds a call to every function entry), which
  inflates small non-inlined functions; the shares are indicative.
- Expected gains listed above are estimates, not measurements, except the LTO figure and
  the isolated-flight floor.
