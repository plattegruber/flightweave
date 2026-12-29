# Benchmark: what one `flightweave::step` costs

[Design](design.md) · [Acceptance](brief/Acceptance.md) ("Evidence to deliver", last bullet)

This is a baseline, not a release gate. Nothing in the core was optimised for it.

**Result in one paragraph.** The provisional target (p95 of 2 ms or less for 84 agents at
20 Hz on one core) is **missed**: 3.9 ms p95 for 84 agents that hardly interact, 14.4 ms
p95 for 84 agents crossing through one another (GCC; Clang 3.1 ms and 11.5 ms). Every tick
of both 84-agent runs is above 2 ms. 30 agents are inside the target when sparse (0.52 ms
p95) and outside it when crowded (2.6 ms). 256 agents cost 28 ms to 46 ms median and 35 ms
to 74 ms p95; in the crowded 256 case more than one tick in five (22 %) takes longer than
the 50 ms coordination period itself.
`step()` made no heap allocation on any tick of any run. The cost is almost entirely
pairwise sweeps against bodies that are too far away to matter, which is cheap to fix
without a spatial index (see [Reading](#reading)). The crowded 256-agent scene also exposes
a **liveness failure**: seven agents never reach their berths (no clearance violation); the
smallest reproduction found is the same scene with 86 agents (see
[Failure](#failure-found-agents-stranded-inside-their-own-formation)).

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
about 20 s of each flight (386, 401 and 454 ticks). In the sparse scenes no order ever
names one.

## Machine and build

| | |
|---|---|
| CPU | Intel(R) Xeon(R) Processor @ 2.30GHz (`/proc/cpuinfo` model name; it gives no model number), 4 logical processors, 1 thread per core, 2300.000 MHz. A KVM guest: caches as reported by the guest are L1d 48 KiB, L2 2 MiB per core |
| OS | Linux 6.18.44 x86-64 |
| Compilers | g++ 13.3.0 (Ubuntu 13.3.0-6ubuntu2~24.04.2); clang++ 18.1.3 (Ubuntu) |
| Flags (core) | `-O3 -DNDEBUG -std=c++20 -fno-exceptions -fno-rtti -ffp-contract=off` plus the project warnings; no `-march`, no LTO |
| Capacity | `FLIGHTWEAVE_MAX_AGENTS` 256, `FLIGHTWEAVE_MAX_GROUPS` 32, `sizeof(Memory)` 246,832 bytes |
| Threads | one, pinned with `taskset -c 1` |

It is a shared virtual machine, not a desktop core. Other work ran on other cores of the
same guest during the measurement (an unrelated test run); the smallest-of-three rule is
what keeps that out of the tables, and the "largest sample" column shows what it did to
single samples. A first attempt that ran the GCC and Clang binaries at the same time
beside two profiling runs gave p95 figures up to 40 % higher and was discarded; the tables
below are from the two binaries run one after the other.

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
`--verbose`, `--help`. The whole default run takes about four minutes per repeat, most of
it the crowded 256 case.

## Results

Time of one `flightweave::step`, milliseconds. "Largest sample" is the largest single
sample of all three repeats.

**GCC 13.3.0**

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() | pair checks / tick mean (max) | candidates / tick mean (max) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.410 | 0.521 | 0.690 | 0.707 | 0.433 | 0.872 | 0 | 1829 (4350) | 31 (60) |
| sparse | 84 | 1081 | 3.072 | 3.889 | 5.190 | 5.313 | 3.238 | 7.425 | 0 | 14682 (34860) | 87 (168) |
| sparse | 256 | 1082 | 27.552 | 35.229 | 47.195 | 48.089 | 29.106 | 48.383 | 0 | 137434 (326400) | 265 (512) |
| crowded | 30 | 966 | 0.534 | 2.577 | 2.980 | 3.082 | 0.872 | 3.276 | 0 | 4288 (16140) | 107 (533) |
| crowded | 84 | 1066 | 4.940 | 14.398 | 15.458 | 15.698 | 5.883 | 19.446 | 0 | 30431 (86203) | 350 (1642) |
| crowded | 256 | 3600 | 46.300 | 74.149 | 83.738 | 86.888 | 49.276 | 130.667 | 0 | 330314 (492893) | 876 (3794) |

**Clang 18.1.3** (same ticks, same work counters, same final state hashes as GCC in all
six cases)

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.349 | 0.423 | 0.614 | 0.625 | 0.358 | 0.649 | 0 |
| sparse | 84 | 1081 | 2.557 | 3.069 | 4.603 | 4.689 | 2.635 | 4.796 | 0 |
| sparse | 256 | 1082 | 22.766 | 27.596 | 41.710 | 42.317 | 23.451 | 42.500 | 0 |
| crowded | 30 | 966 | 0.424 | 2.102 | 2.417 | 2.554 | 0.719 | 2.588 | 0 |
| crowded | 84 | 1066 | 3.921 | 11.545 | 12.262 | 12.734 | 4.769 | 12.988 | 0 |
| crowded | 256 | 3600 | 41.718 | 61.409 | 69.616 | 72.637 | 43.004 | 90.818 | 0 |

**Allocations.** `operator new` was called 0 times inside `step()`, on the first tick and
on every later tick of every repeat, in all cases and with both compilers. (The host
around it allocates: 7,763 to 28,844 calls per recorded run.)

**Memory.** Bytes the core needs, and process peak RSS in kB (GCC).

| case | agents | Workspace | Memory (each of 2) | orders | core total | peak RSS, host recording the flight | peak RSS, `--lean` |
|---|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 97,024 | 246,832 | 11,280 | 601,968 | 31,980 | 4,724 |
| sparse | 84 | 262,912 | 246,832 | 31,584 | 788,160 | 79,988 | 5,268 |
| sparse | 256 | 791,296 | 246,832 | 96,256 | 1,381,216 | 232,096 | 6,112 |
| crowded | 30 | 98,560 | 246,832 | 11,280 | 603,504 | 29,488 | 5,460 |
| crowded | 84 | 264,448 | 246,832 | 31,584 | 789,696 | 79,108 | 5,488 |
| crowded | 256 | 792,832 | 246,832 | 96,256 | 1,382,752 | 757,996 | 6,480 |

The core's own footprint is fixed by the capacities: 0.6 MB to 1.4 MB. `Memory` does not
shrink with the agent count (it is sized for `FLIGHTWEAVE_MAX_AGENTS`). The large RSS
figures are the host's recording of every physics tick, not the library.

**Outcome** of the judged run (identical for both compilers).

| case | agents | result | arrived | simulated s | min swept gap m | between | rejected ticks | blocked agent-s | waiting agent-s | statuses (agent-ticks) |
|---|---:|---|---:|---:|---:|---|---:|---:|---:|---|
| sparse | 30 | pass | 30 / 30 | 53.93 | 3.793 | 1009 and agent 1010 at 27.35 s | 0 | 0.00 | 0.00 | valid 32370 |
| sparse | 84 | pass | 84 / 84 | 54.05 | 3.793 | 1009 and agent 1010 at 27.35 s | 0 | 0.00 | 0.00 | valid 90804 |
| sparse | 256 | pass | 256 / 256 | 54.07 | 3.687 | 1123 and agent 1124 at 24.65 s | 0 | 0.00 | 0.00 | valid 276992 |
| crowded | 30 | pass | 30 / 30 | 48.28 | 3.281 | 2001 and agent 2003 at 18.83 s | 0 | 0.00 | 0.00 | valid 28980 |
| crowded | 84 | pass | 84 / 84 | 53.30 | 2.624 | 1003 and agent 1009 at 44.16 s | 0 | 0.00 | 5.45 | valid 89435, waiting 109 |
| crowded | 256 | **FAIL** | 249 / 256 | 180.00 | 1.924 | 1005 and agent 1011 at 14.30 s | 0 | 805.85 | 162.60 | valid 902231, waiting 3252, blocked 16117 |

No case came under the required 1 m; no order was `UnavoidableConflict`; no tick was
rejected. Peak speed at most 13.3 m/s and peak acceleration 1.8 m/s² in every case.

## Reading

**The target.** Against "p95 ≤ 2 ms for 84 agents": sparse 3.889 ms (GCC) / 3.069 ms
(Clang), crowded 14.398 ms / 11.545 ms. Not one tick of either 84-agent run is under 2 ms
with GCC (the first tick, with an empty Memory, is the cheapest at 2.0 ms). The design
record's risk 2 anticipated the crowded miss; the sparse miss is the more telling one,
because nothing is happening in that scene.

**Cost follows pair checks, and pair checks follow n², not contention.** Total step time
divided by total pair checks is 149 ns to 237 ns in every case (GCC), and the sparse scene
spends 14,682 pair checks per tick at 84 agents: 175 per agent, 2.1 for each of the 83
other bodies, although no agent has anything but its own five flight mates within 46 m and
no order ever names a limiter. At 256 it is 537 per agent, again 2.1 per body. The
selection lists every other body for every agent and then sweeps each of them about twice
per tick (contingency and intent), either as the "cull" sweeps or as the first candidate's
own checks; the culls are themselves full sweeps. From 30 to 84 to 256 agents the sparse
median grows 7.5× and then 9.0×; n² predicts 7.8× and 9.3×.

What the same flights cost when nobody else is in the snapshot, measured with
`--agents 6,12 --case sparse` (GCC): one flight of six 0.024 ms median, 0.027 ms p95; two
flights 0.076 ms and 0.090 ms. Fourteen separate flights of six would therefore cost about
14 × 0.024 = 0.34 ms where sparse-84 costs 3.07 ms, and forty-three about 1.0 ms where
sparse-256 costs 27.6 ms. Nine tenths of the sparse 84 time, and more than nineteen
twentieths at 256, is spent establishing that far bodies are far.

**Crowding adds candidates on top.** In the crowded scenes the median outside the crossing
is the same n² floor (crowded-84: 4.8 ms median over the ticks in which fewer than half
the agents are limited), and the crossing itself costs 7.1 ms median and up to 15.7 ms,
with up to 1,642 candidates and 86,203 pair checks in one tick (19.5 candidates and 1,026
pair checks per agent). The p95 lands inside the crossing because the crossing lasts about
20 s of a 53 s flight.

**Where the time goes inside `step()`.** `perf` is not available on this machine; the
attribution is from `gprof` on a `-O3 -pg` build of the same sources (`--lean`, so the host
does little). Self time, as a share of the whole process:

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

An experiment that changes no source: the same GCC build with link-time optimisation
(`-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON`) gave, for 84 agents, sparse 2.441 ms median /
3.156 ms p95 and crowded 3.884 ms / 12.027 ms, with the same state hashes: about 20 % and
16 % off the p95. The sweep's helpers live in other translation units and are called two
to four billion times in a crowded 256 run.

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
   Expected: sparse-84 from 3.1 ms median toward the measured 0.34 ms floor plus the pair
   loop, i.e. well under 1 ms, p95 under the target; sparse-256 from 28 ms to a few ms.
   Crowded p95 is harder to predict: the n² floor (4.8 ms of the 4.9 ms median at 84)
   goes, the crossing's candidate work stays; a guess is 14 ms → 4 to 6 ms p95.
2. *Do the far-field work once per agent per tick, not once per pass.* The culls are
   repeated for every rest velocity an agent tries. Expected: matters in crowded and
   stalled scenes only; bounded by the 62.9 % share above at 256, and less after (1).
3. *Inline the sweep's inner helpers* (headers, or LTO for the library). Measured with LTO:
   16 % to 20 % of p95 at 84, results bit-identical.
4. *Cheaper `list_bodies`*: `required_gap`, `responsibility` and `anticipation_time` are
   recomputed per ordered pair per tick; compute them only for bodies that survive (1).
   Expected: the 7 % to 11 % share, and it removes the residue that would otherwise call
   for an index at 256.
5. *Fewer candidates at the peak.* Up to 19.5 candidates per agent in the worst crowded-84
   tick. After (1) each costs sweeps against near bodies only. Not quantified.
6. *A uniform grid*, only if 256 agents need more than (1) to (4) deliver.

## Failure found: agents stranded inside their own formation

Kept in the benchmark as it is. In crowded-256, 7 of 256 agents never arrive. There is no
clearance violation (minimum 1.924 m) and no `UnavoidableConflict`; the agents stop, go
`Waiting`, flip side, and end `Blocked` with `host_assist` for the rest of the 180 s
(805.85 agent-seconds blocked). Verbatim:

    outcome          FAIL: arrived 249 of 256; min swept gap 1.924 m (agent 1005, agent 1011, t=14.30 s), required 1.00 m
                     agent-agent 1.924 m (agent 1005, agent 1011, t=14.30 s); obstacle 3.318 m (agent 1020, obstacle 1, t=23.68 s)
                     blocked 805.85 agent-s, waiting 162.60 agent-s, host assist asked on 16117 agent-ticks, peak speed 13.300 m/s, peak acceleration 1.8000 m/s^2; state hash 993729132ecf946d
      FAILED arrival: agent 1011 did not finish: 150.626 m from its finish at 0.004 m/s when the run ended
      FAILED arrival: agent 1033 did not finish: 87.605 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1046 did not finish: 57.015 m from its finish at 0.003 m/s when the run ended
      FAILED arrival: agent 1078 did not finish: 23.512 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1085 did not finish: 19.045 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1087 did not finish: 2.805 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1089 did not finish: 3.904 m from its finish at 0.000 m/s when the run ended
      first Blocked order: agent 1087 at 56.30 s (reason stalled, limited by nothing 4294967295)

All seven are members of team A, the School group, and all are stopped inside or just
behind the block of berths.

**Smallest reproduction found** (about 25 s of wall time; the scene is built from the
count alone, its `seed` field is 20260 and nothing reads it):

    mkdir -p out
    ./build/bench/flightweave_benchmark --agents 86 --case crowded --repeat 1 --trace out/bench-
    python3 tools/plot_trace.py out/bench-crowded-86.csv out/bench-crowded-86.svg      # optional

    outcome          FAIL: arrived 84 of 86; min swept gap 2.894 m (agent 2008, agent 2010, t=13.95 s), required 1.00 m
      FAILED arrival: agent 1010 did not finish: 33.823 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1028 did not finish: 6.092 m from its finish at 0.000 m/s when the run ended
      first Blocked order: agent 1028 at 60.60 s (reason stalled, limited by agent 1030)
      STRANDED agent 1010 ended at (-2.37, 196.37, 3.28), 33.823 m from its finish, 0.000 m/s; last order: status blocked, reason stalled, phase yield, limited by agent 1027; blocked 99.55 s, waiting 27.75 s in all
      STRANDED agent 1028 ended at (2.92, 192.76, 11.20), 6.092 m from its finish, 0.000 m/s; last order: status blocked, reason stalled, phase yield, limited by agent 1030; blocked 119.40 s, waiting 15.80 s in all

What the trace shows there. Agent 1010's berth is (0, 230, 6), three ranks ahead of where
it ends; the crossing delayed it, and when it gets there the ranks between it and its berth
(y = 206 and 218) are already occupied at 12 m pitch. It flies straight at its berth, into
the back of the parked block, and stops at (−2.4, 196.4, 3.3) with 3.27 m of surface gap to
the parked agent 1027. That spot is 4.3 m from the berth of agent 1028, (0, 194, 6), which
therefore cannot be entered; 1028 stops 6.1 m short. Both then run the stall ladder
(waiting from 41.3 s and 48.7 s, agent 1010 flips side at 58.5 s, blocked from 60.6 s and
65.5 s) and neither moves more than half a metre afterwards. Neither backs out, and nothing
routes a late member round the block of occupied berths instead of through it. A gap
between two parked neighbours at 12 m pitch is 5.4 m, less than the 8.6 m a body needs to
pass with 1 m on each side; the diagonal openings (1.89 m of clearance at the centre of
four berths) are not found.

Agent counts tried in the crowded scene, one run each: 30 and 84 pass (the tables), 90 and
92 pass, 86, 88, 96, 128, 130, 160, 200 and 256 fail the same way with 2 to 9 agents
stranded. It is not a matter of the 4-wide column fitting the lane: 86 to 128 fly 3 wide.
Whether a given count strands anybody depends on who is delayed in the crossing.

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
