# Benchmark: what one `flightweave::step` costs

[Design](design.md) · [Acceptance](brief/Acceptance.md) ("Evidence to deliver", last bullet)

This is a baseline, not a release gate. Nothing in the core was optimised for it.

**Result in one paragraph.** The provisional target (p95 of 2 ms or less for 84 agents at
20 Hz on one core) is **missed**: 4.6 ms p95 for 84 agents that hardly interact, 15.4 ms
p95 for 84 agents crossing through one another (GCC; Clang 3.2 ms and 12.5 ms). Every tick
of both 84-agent runs is above 2 ms. 30 agents are inside the target when sparse (0.59 ms
p95) and outside it when crowded (2.8 ms). 256 agents cost 33 ms to 52 ms median and 44 ms
to 79 ms p95 with GCC; in the crowded 256 case the median tick, 52 ms, is itself longer than
the 50 ms coordination period (Clang: 45 ms).
`step()` made no heap allocation on any tick of any run. The cost is almost entirely
pairwise sweeps against bodies that are too far away to matter, which is cheap to fix
without a spatial index (see [Reading](#reading)). The crowded 256-agent scene also exposed
a **liveness failure**: eleven agents never reached their berths (no clearance violation);
the smallest reproduction found was the same scene with 86 agents. All 86 and all 256 arrive
now, and at eight small shifts of the scene every agent arrives in 38 of 40 flights at 86 to
256 agents where it was 4 of 40; what still strands asks for help and can be helped (see
[Failure](#failure-found-agents-stranded-inside-their-own-formation)).

**After the changes that answer it** (design record 4.3 "Round taken berths", 4.9
"Stand-off"). The outcome table under [Results](#results) and the first part of
[Failure](#failure-found-agents-stranded-inside-their-own-formation) were measured on the
present code with GCC, and the flights `ctest` flies also with Clang. The Memory and core
total columns are the present sizes. The timing and RSS tables, the profile and every figure
in milliseconds on this page were **not** measured again and describe the core before the
change: the sparse flights and crowded 30 are the same flights, figure for figure; crowded
84 and crowded 256 are different flights now (1191 and 1496 coordination ticks, 1057 and
3600 in the timing tables), and the route adds work of its own to the ticks of agents whose
line to their berth is closed. What that costs is not known until the tables are measured
again.

**What on this page was measured when.** The tables under [Results](#results), the outcome
of every flight, the reproduction block, the isolated-flight floor and the agent counts under
[Failure](#failure-found-agents-stranded-inside-their-own-formation) were measured on the
code as it is now, after the review fixes, with nothing else running on the machine. Two
things were not repeated and say so where they stand: the `gprof` profile and the link-time
optimisation experiment, both from an earlier core, and the split of crowded-84 into ticks
inside and outside the crossing.

**Against the previous measurement** (the first merged core; median / p95 in ms, GCC then
Clang). sparse 30: 0.431 / 0.532 and 0.363 / 0.432; sparse 84: 3.120 / 3.904 and
2.616 / 3.141; sparse 256: 28.319 / 36.528 and 23.262 / 28.152; crowded 30: 0.545 / 2.620
and 0.447 / 2.234; crowded 84: 5.055 / 14.642 and 4.103 / 12.158; crowded 256:
46.559 / 76.303 and 42.000 / 62.367. With Clang the present core is 1 % to 3 % slower on the
median in the five cases that fly the same or nearly the same flight. With GCC it is 6 % to
15 % slower on the median and 5 % to 21 % on the p95, on the same number of pair checks in
the three sparse cases and crowded 30. So GCC now spends more per sweep than it did and
Clang does not; which of the changes to the sweep and to the candidates did that was **not
looked for**. Outcomes that moved since then: crowded 84 arrives in 52.83 s with 0.20
agent-seconds of waiting (53.30 s and 5.45 before); crowded 256 strands 11 agents where it
stranded 6, and 3 on an intermediate core. That last step was traced to one commit: with the
core of the commit before "candidates: limit the speed first and shorten to the attainable
acceleration second" 253 of 256 arrive, with that commit 245, and 86 of 88 become 85 of 88.
The change corrects which accelerations a candidate may use at the speed cap; nothing in it
is about berths. Who strands in this scene depends on who is delayed in the crossing, and a
small change in the candidates moves that.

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
about 20 s of each flight (386, 401 and 438 ticks). In the sparse scenes no order ever
names one.

## Machine and build

| | |
|---|---|
| CPU | Intel(R) Xeon(R) Processor @ 2.30GHz (`/proc/cpuinfo` model name; it gives no model number), 4 logical processors, 1 thread per core, 2300.000 MHz. A KVM guest: caches as reported by the guest are L1d 48 KiB, L2 2 MiB per core |
| OS | Linux 6.18.44 x86-64 |
| Compilers | g++ 13.3.0 (Ubuntu 13.3.0-6ubuntu2~24.04.2); clang++ 18.1.3 (Ubuntu) |
| Flags (core) | `-O3 -DNDEBUG -std=c++20 -fno-exceptions -fno-rtti -ffp-contract=off` plus the project warnings; no `-march`, no LTO |
| Capacity | `FLIGHTWEAVE_MAX_AGENTS` 256, `FLIGHTWEAVE_MAX_GROUPS` 32, `sizeof(Memory)` 261,168 bytes |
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
`--verbose`, `--help`. The whole default run takes about five minutes per repeat with GCC,
most of it the crowded 256 case.

## Results

Time of one `flightweave::step`, milliseconds. "Largest sample" is the largest single
sample of all three repeats.

**GCC 13.3.0**

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() | pair checks / tick mean (max) | candidates / tick mean (max) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.459 | 0.588 | 0.751 | 0.886 | 0.480 | 1.354 | 0 | 1829 (4350) | 31 (60) |
| sparse | 84 | 1081 | 3.381 | 4.673 | 5.563 | 5.711 | 3.592 | 8.863 | 0 | 14682 (34860) | 87 (168) |
| sparse | 256 | 1082 | 32.631 | 44.042 | 50.759 | 52.536 | 33.499 | 75.881 | 0 | 137434 (326400) | 265 (512) |
| crowded | 30 | 966 | 0.581 | 2.764 | 3.189 | 3.287 | 0.943 | 4.632 | 0 | 4288 (16140) | 107 (533) |
| crowded | 84 | 1057 | 5.391 | 15.447 | 16.501 | 17.317 | 6.386 | 24.070 | 0 | 30367 (86203) | 352 (1642) |
| crowded | 256 | 3600 | 52.328 | 79.133 | 91.492 | 97.766 | 54.824 | 143.858 | 0 | 338293 (492484) | 933 (3795) |

The 30- and 84-agent cases again, alone (`--agents 30,84 --repeat 3`), straight after the
two full runs. The medians repeat to within 3 %, the p95 to within 4 %. A single-repeat
`--lean` run afterwards gave 3.331 ms median and 4.200 ms p95 for sparse 84; its p95 is the
least settled figure on this page (4.2 ms to 4.7 ms).

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.449 | 0.566 | 0.744 | 0.759 | 0.475 | 0.775 |
| sparse | 84 | 1081 | 3.371 | 4.551 | 5.684 | 6.177 | 3.566 | 8.822 |
| crowded | 30 | 966 | 0.586 | 2.787 | 3.246 | 3.331 | 0.958 | 4.352 |
| crowded | 84 | 1057 | 5.444 | 15.926 | 17.192 | 18.405 | 6.494 | 28.243 |

**Clang 18.1.3** (same ticks, same work counters, same final state hashes as GCC in all
six cases)

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.367 | 0.435 | 0.638 | 0.649 | 0.382 | 0.671 | 0 |
| sparse | 84 | 1081 | 2.663 | 3.215 | 4.744 | 4.840 | 2.770 | 6.985 | 0 |
| sparse | 256 | 1082 | 23.798 | 28.993 | 42.730 | 43.229 | 24.470 | 49.927 | 0 |
| crowded | 30 | 966 | 0.456 | 2.309 | 2.664 | 2.751 | 0.784 | 3.412 | 0 |
| crowded | 84 | 1057 | 4.158 | 12.492 | 13.301 | 13.574 | 5.151 | 19.937 | 0 |
| crowded | 256 | 3600 | 45.099 | 64.866 | 73.228 | 75.935 | 46.179 | 127.705 | 0 |

Clang is 14 % to 27 % faster than GCC on the median and 16 % to 34 % on the p95.

**Allocations.** `operator new` was called 0 times inside `step()`, on the first tick and
on every later tick of every repeat, in all cases and with both compilers. (The host
around it allocates: 7,763 to 28,844 calls per recorded run.)

**Memory.** Bytes the core needs, and process peak RSS in kB (GCC).

| case | agents | Workspace | Memory (each of 2) | orders | core total | peak RSS, host recording the flight | peak RSS, `--lean` |
|---|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 97,024 | 261,168 | 11,280 | 630,640 | 32,548 | 4,920 |
| sparse | 84 | 262,912 | 261,168 | 31,584 | 816,832 | 81,436 | 5,300 |
| sparse | 256 | 791,296 | 261,168 | 96,256 | 1,409,888 | 236,440 | 6,128 |
| crowded | 30 | 98,560 | 261,168 | 11,280 | 632,176 | 29,972 | 5,544 |
| crowded | 84 | 264,448 | 261,168 | 31,584 | 818,368 | 79,892 | 5,572 |
| crowded | 256 | 792,832 | 261,168 | 96,256 | 1,411,424 | 772,200 | 6,564 |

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

**The target.** Against "p95 ≤ 2 ms for 84 agents": sparse 4.673 ms (GCC) / 3.215 ms
(Clang), crowded 15.447 ms / 12.492 ms. Not one tick of either 84-agent run is under 2 ms
with GCC (the first tick, with an empty Memory, is the cheapest at 2.2 ms). The design
record's risk 2 anticipated the crowded miss; the sparse miss is the more telling one,
because nothing is happening in that scene.

**Cost follows pair checks, and pair checks follow n², not contention.** Total step time
divided by total pair checks is 162 ns to 262 ns in every case (GCC), and the sparse scene
spends 14,682 pair checks per tick at 84 agents: 175 per agent, 2.1 for each of the 83
other bodies, although no agent has anything but its own five flight mates within 46 m and
no order ever names a limiter. At 256 it is 537 per agent, again 2.1 per body. The
selection lists every other body for every agent and then sweeps each of them about twice
per tick (contingency and intent), either as the "cull" sweeps or as the first candidate's
own checks; the culls are themselves full sweeps. From 30 to 84 to 256 agents the sparse
median grows 7.4× and then 9.7×; n² predicts 7.8× and 9.3×.

What the same flights cost when nobody else is in the snapshot, measured with
`--agents 6,12 --case sparse` (GCC): one flight of six 0.026 ms median, 0.031 ms p95; two
flights 0.083 ms and 0.098 ms. Fourteen separate flights of six would therefore cost about
14 × 0.026 = 0.36 ms where sparse-84 costs 3.38 ms, and forty-three about 1.1 ms where
sparse-256 costs 32.6 ms. Almost nine tenths of the sparse 84 time, and more than nineteen
twentieths at 256, is spent establishing that far bodies are far.

**Crowding adds candidates on top.** In the crowded scenes the median outside the crossing
is the same n² floor (crowded-84, in the previous measurement: 4.9 ms median over the ticks
in which fewer than half the agents are limited, 7.3 ms median and up to 16.0 ms inside the
crossing; that split was not made again). The worst tick has up to 1,642 candidates and
86,203 pair checks (19.5 candidates and 1,026 pair checks per agent), now as then. The p95 lands inside the crossing because the crossing lasts about
20 s of a 53 s flight.

**Where the time goes inside `step()`.** `perf` is not available on this machine; the
attribution is from `gprof` on a `-O3 -pg` build (`--lean`, so the host does little).
*This profile was taken on the core the benchmark was written for and has not been
repeated since.* The work counters of the three sparse cases are the same to the last pair
check on the present core; crowded 84 and crowded 256 fly differently now. The sweep itself
was changed in between (it no longer refines a growing keep-out by halving), so the shares
below are a guide to where the time went then, not a measurement of the present code.
Self time, as a share of the whole process:

| function | sparse 84 | crowded 84 | sparse 256 | crowded 256 |
|---|---:|---:|---:|---:|
| `sweep` | 56.0 % | 60.8 % | 67.1 % | 68.8 % |
| `chord_closest`, `linear_approach`, `radius_range` (called from the sweep, not inlined) | 14.5 % | 14.2 % | 14.4 % | 17.0 % |
| `list_bodies` and what it calls (`anticipation_time`, `responsibility`, `find_side`) | 10.7 % | 6.6 % | 11.0 % | 6.7 % |
| everything else in the core (candidates, preference, orders, validation, membership) | 5.6 % | 11.0 % | 4.4 % | 4.9 % |
| host and hashing outside `step()` | 13.3 % | 7.4 % | 3.1 % | 2.6 % |

So 70 % to 86 % of the process, which is 81 % to 88 % of `step()`, is the sweep and its
three helpers, and in the sparse scenes most of the rest is listing the bodies. Sweep calls per tick in the
profile equal the pair checks above (31.7 M calls over two repeats of sparse-84 is 14.7 k
per tick). `gprof` attributes the sweep time to callers by call count: in sparse 84 and
256 roughly half to `apply_culls` and half to `run_intent` (37.7 % and 33.4 % of the
process at 84, 43.7 % and 39.1 % at 256); in crowded 256 `apply_culls` and what it calls
are 62.9 % of the process and `run_intent` 26.1 %. `apply_culls` ran 4.07 M times there
for 921,600 agent-ticks, 4.4 times per agent per tick: the cull sweeps are redone for
each of the 3.4 passes (rest velocities) an agent averages. Call-count attribution
assumes every sweep costs the same, which is only roughly true.

An experiment that changes no source, made on the earlier core and not repeated: the same
GCC build with link-time optimisation
(`-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON`) gave, for 84 agents, sparse 2.679 ms median /
3.522 ms p95 and crowded 4.262 ms / 12.894 ms, with the same state hashes: about 10 % and
12 % off the p95 (14 % and 15 % off the median). The sweep's helpers live in other
translation units and are called two to four billion times in a crowded 256 run.

**Is a spatial index warranted at 256?** Not yet, and not first. The first step is a
constant-time rejection per pair before any sweep is run (a conservative reach bound, or
a bounding sphere kept with each published path). That needs no index: at 256 agents it is
65,280 ordered pairs per tick, a few nanoseconds each. It attacks the 90 %; an index
attacks what is left. What is left then is `list_bodies`, which today costs 30 ns to 56 ns
per ordered pair in the profile (sparse 256: 2.83 s self and 1.13 s in what it calls, for
70.6 M bodies): 0.2 ms to 0.4 ms per tick at 84, which fits the target, and 2 ms to 4 ms
per tick at 256, plus the pair rejection itself. If 256
agents are to be held to a low-single-millisecond budget, that residue is what a uniform
grid over the snapshot would remove, and only then is it worth its determinism and
capacity questions (cell order, fixed workspace). For the 84-agent target it is not
needed. None of this is measured on changed code; the candidates and their expected gains
are estimates from the counts above.

**Optimisation candidates**, in the order they should be tried (the core was not touched):

1. *Reject far pairs before sweeping* (in `list_bodies` or ahead of `apply_culls`).
   Expected: sparse-84 from 3.4 ms median toward the measured 0.36 ms floor plus the pair
   loop, i.e. well under 1 ms, p95 under the target; sparse-256 from 33 ms to a few ms.
   Crowded p95 is harder to predict: the n² floor (most of the 5.4 ms median at 84)
   goes, the crossing's candidate work stays; a guess is 15 ms → 4 to 6 ms p95.
2. *Do the far-field work once per agent per tick, not once per pass.* The culls are
   repeated for every rest velocity an agent tries. Expected: matters in crowded and
   stalled scenes only; bounded by the 62.9 % share above at 256, and less after (1).
3. *Inline the sweep's inner helpers* (headers, or LTO for the library). Measured with LTO:
   10 % to 12 % of p95 at 84, results bit-identical.
4. *Cheaper `list_bodies`*: `required_gap`, `responsibility` and `anticipation_time` are
   recomputed per ordered pair per tick; compute them only for bodies that survive (1).
   Expected: the 7 % to 11 % share, and it removes the residue that would otherwise call
   for an index at 256.
5. *Fewer candidates at the peak.* Up to 19.5 candidates per agent in the worst crowded-84
   tick. After (1) each costs sweeps against near bodies only. Not quantified.
6. *A uniform grid*, only if 256 agents need more than (1) to (4) deliver.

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
