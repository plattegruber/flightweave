# Benchmark: what one `flightweave::step` costs

[Design](design.md) · [Acceptance](brief/Acceptance.md) ("Evidence to deliver", last bullet)

This is a baseline, not a release gate. Nothing in the core was optimised for it.

**Result in one paragraph.** The provisional target (p95 of 2 ms or less for 84 agents at
20 Hz on one core) is **missed**: 3.9 ms p95 for 84 agents that hardly interact, 14.6 ms
p95 for 84 agents crossing through one another (GCC; Clang 3.1 ms and 12.2 ms). Every tick
of both 84-agent runs is above 2 ms. 30 agents are inside the target when sparse (0.53 ms
p95) and outside it when crowded (2.6 ms). 256 agents cost 28 ms to 47 ms median and 37 ms
to 76 ms p95; in the crowded 256 case nearly one tick in five (19 %) takes longer than
the 50 ms coordination period itself.
`step()` made no heap allocation on any tick of any run. The cost is almost entirely
pairwise sweeps against bodies that are too far away to matter, which is cheap to fix
without a spatial index (see [Reading](#reading)). The crowded 256-agent scene also exposes
a **liveness failure**: six agents never reach their berths (no clearance violation); the
smallest reproduction found is the same scene with 86 agents (see
[Failure](#failure-found-agents-stranded-inside-their-own-formation)).

**The core has changed once since these tables were measured** (the stall measure of
design.md 4.9, which changes what a stalled agent does and not what a tick costs). Spot
measurements on the changed core, GCC, the 30 and 84 cases as the smallest of three repeats
and the 256 cases as single runs on a machine doing other work: sparse 0.428 / 0.539 ms
(median / p95) at 30, 3.158 / 4.007 ms at 84, 30.1 / 38.3 ms at 256; crowded 0.553 / 2.713 ms,
5.083 / 15.075 ms and 47.2 / 82.3 ms. Outcomes that moved: crowded-84 arrives 84 of 84 with
0.20 agent-seconds of waiting (5.45 before) and a smallest gap of 2.636 m; crowded-256 arrives
253 of 256 (250 before; agents 1011, 1033 and 1078 stranded) with a smallest gap of 1.840 m;
86 agents still arrive 84 of 86, 88 arrive 86 of 88, 90 arrive 90 of 90. The tables below were
not redone. The printed output under "Smallest reproduction found", and the times and
distances quoted from its trace, were: they are what the command prints on the changed core
(Clang and GCC agree to the last digit shown).

Everything else on this page was measured again on the code as merged before that change
(the benchmark was first written against an earlier core), except the `gprof` profile, which
says so where it stands. The earlier figures are given once, under the tables, for comparison.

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
| Capacity | `FLIGHTWEAVE_MAX_AGENTS` 256, `FLIGHTWEAVE_MAX_GROUPS` 32, `sizeof(Memory)` 257,072 bytes |
| Threads | one, pinned with `taskset -c 1` |

It is a shared virtual machine, not a desktop core. The tables below are from the two
binaries run one after the other with nothing else started beside them; the
smallest-of-three rule is what keeps the rest of the machine out of the tables, and the
"largest sample" column shows what it did to single samples. It does not always succeed:
in the GCC run something disturbed all three repeats of the sparse 84 case (they take
five seconds each), and that row is given as measured, with the same case repeated alone
straight afterwards beneath the table. An earlier attempt that ran the GCC and Clang
binaries at the same time beside two profiling runs gave p95 figures up to 40 % higher and
was discarded.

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
| sparse | 30 | 1079 | 0.431 | 0.532 | 0.702 | 0.720 | 0.449 | 0.817 | 0 | 1829 (4350) | 31 (60) |
| sparse | 84 (disturbed, see below) | 1081 | 3.301 | 4.992 | 6.337 | 6.965 | 3.499 | 8.566 | 0 | 14682 (34860) | 87 (168) |
| sparse | 256 | 1082 | 28.319 | 36.528 | 47.704 | 48.525 | 30.095 | 68.279 | 0 | 137434 (326400) | 265 (512) |
| crowded | 30 | 966 | 0.545 | 2.620 | 3.046 | 3.129 | 0.892 | 3.167 | 0 | 4288 (16140) | 107 (533) |
| crowded | 84 | 1066 | 5.055 | 14.642 | 15.697 | 15.980 | 6.011 | 23.134 | 0 | 30431 (86203) | 350 (1642) |
| crowded | 256 | 3600 | 46.559 | 76.303 | 86.298 | 89.850 | 49.487 | 128.148 | 0 | 327639 (492893) | 867 (3794) |

The 30- and 84-agent cases again, alone (`--agents 30,84 --repeat 3`), straight after the
runs above. Three of the four rows repeat to within 3 %; sparse 84 does not, and this is
the figure used for it in the rest of the page. A single-repeat `--lean` run in between
gave 3.150 ms median and 3.937 ms p95 for it.

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.421 | 0.531 | 0.707 | 0.719 | 0.446 | 0.735 |
| sparse | 84 | 1081 | 3.120 | 3.904 | 5.289 | 5.396 | 3.277 | 5.450 |
| crowded | 30 | 966 | 0.542 | 2.621 | 3.042 | 3.136 | 0.891 | 4.809 |
| crowded | 84 | 1066 | 5.021 | 14.644 | 15.678 | 15.920 | 5.994 | 15.960 |

**Clang 18.1.3** (same ticks, same work counters, same final state hashes as GCC in all
six cases)

| case | agents | ticks | median | p95 | p99 | max | mean | largest sample | allocations in step() |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 1079 | 0.363 | 0.432 | 0.629 | 0.640 | 0.377 | 0.719 | 0 |
| sparse | 84 | 1081 | 2.616 | 3.141 | 4.669 | 4.772 | 2.712 | 4.797 | 0 |
| sparse | 256 | 1082 | 23.262 | 28.152 | 42.276 | 42.899 | 23.992 | 43.075 | 0 |
| crowded | 30 | 966 | 0.447 | 2.234 | 2.575 | 2.660 | 0.760 | 2.695 | 0 |
| crowded | 84 | 1066 | 4.103 | 12.158 | 13.018 | 13.319 | 4.994 | 13.436 | 0 |
| crowded | 256 | 3600 | 42.000 | 62.367 | 71.204 | 74.386 | 43.428 | 110.491 | 0 |

**Against the core the benchmark was written for** (GCC, median / p95 then; the tables
above are now). sparse: 0.410 / 0.521, 3.072 / 3.889, 27.552 / 35.229; crowded:
0.534 / 2.577, 4.940 / 14.398, 46.300 / 74.149. The merged core is a little slower in
every case: 1 % to 5 % on the median, 0.4 % to 4 % on the p95. Two runs of one binary
differ by up to about 2 % on this machine, so the difference is at the edge of what the
method resolves; `Memory` grew by 4 % in between. Five of the six cases do the same work
to the last pair check; only crowded 256 flies differently (below).

**Allocations.** `operator new` was called 0 times inside `step()`, on the first tick and
on every later tick of every repeat, in all cases and with both compilers. (The host
around it allocates: 7,763 to 28,844 calls per recorded run.)

**Memory.** Bytes the core needs, and process peak RSS in kB (GCC).

| case | agents | Workspace | Memory (each of 2) | orders | core total | peak RSS, host recording the flight | peak RSS, `--lean` |
|---|---:|---:|---:|---:|---:|---:|---:|
| sparse | 30 | 97,024 | 257,072 | 11,280 | 622,448 | 32,028 | 4,892 |
| sparse | 84 | 262,912 | 257,072 | 31,584 | 808,640 | 80,036 | 5,272 |
| sparse | 256 | 791,296 | 257,072 | 96,256 | 1,401,696 | 232,144 | 6,164 |
| crowded | 30 | 98,560 | 257,072 | 11,280 | 623,984 | 29,536 | 5,488 |
| crowded | 84 | 264,448 | 257,072 | 31,584 | 810,176 | 79,156 | 5,516 |
| crowded | 256 | 792,832 | 257,072 | 96,256 | 1,403,232 | 758,040 | 6,508 |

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
| crowded | 256 | **FAIL** | 250 / 256 | 180.00 | 1.924 | 1005 and agent 1011 at 14.30 s | 0 | 705.05 | 107.30 | valid 905353, waiting 2146, blocked 14101 |

No case came under the required 1 m; no order was `UnavoidableConflict`; no tick was
rejected. Peak speed at most 13.3 m/s and peak acceleration 1.8 m/s² in every case.

## Reading

**The target.** Against "p95 ≤ 2 ms for 84 agents": sparse 3.904 ms (GCC) / 3.141 ms
(Clang), crowded 14.642 ms / 12.158 ms. Not one tick of either 84-agent run is under 2 ms
with GCC (the first tick, with an empty Memory, is the cheapest at 2.1 ms). The design
record's risk 2 anticipated the crowded miss; the sparse miss is the more telling one,
because nothing is happening in that scene.

**Cost follows pair checks, and pair checks follow n², not contention.** Total step time
divided by total pair checks is 151 ns to 245 ns in every case (GCC), and the sparse scene
spends 14,682 pair checks per tick at 84 agents: 175 per agent, 2.1 for each of the 83
other bodies, although no agent has anything but its own five flight mates within 46 m and
no order ever names a limiter. At 256 it is 537 per agent, again 2.1 per body. The
selection lists every other body for every agent and then sweeps each of them about twice
per tick (contingency and intent), either as the "cull" sweeps or as the first candidate's
own checks; the culls are themselves full sweeps. From 30 to 84 to 256 agents the sparse
median grows 7.4× and then 9.1×; n² predicts 7.8× and 9.3×.

What the same flights cost when nobody else is in the snapshot, measured with
`--agents 6,12 --case sparse` (GCC): one flight of six 0.025 ms median, 0.030 ms p95; two
flights 0.079 ms and 0.093 ms. Fourteen separate flights of six would therefore cost about
14 × 0.025 = 0.35 ms where sparse-84 costs 3.12 ms, and forty-three about 1.1 ms where
sparse-256 costs 28.3 ms. Almost nine tenths of the sparse 84 time, and more than nineteen
twentieths at 256, is spent establishing that far bodies are far.

**Crowding adds candidates on top.** In the crowded scenes the median outside the crossing
is the same n² floor (crowded-84: 4.9 ms median over the ticks in which fewer than half
the agents are limited), and the crossing itself costs 7.3 ms median and up to 16.0 ms,
with up to 1,642 candidates and 86,203 pair checks in one tick (19.5 candidates and 1,026
pair checks per agent). The p95 lands inside the crossing because the crossing lasts about
20 s of a 53 s flight.

**Where the time goes inside `step()`.** `perf` is not available on this machine; the
attribution is from `gprof` on a `-O3 -pg` build (`--lean`, so the host does little).
*This profile was taken on the core the benchmark was written for and was not repeated
after the merge.* The work counters of the sparse 84, crowded 84 and sparse 256 cases are
the same to the last pair check on the merged core; crowded 256 now does 0.8 % fewer.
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

An experiment that changes no source: the same GCC build with link-time optimisation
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
   Expected: sparse-84 from 3.1 ms median toward the measured 0.35 ms floor plus the pair
   loop, i.e. well under 1 ms, p95 under the target; sparse-256 from 28 ms to a few ms.
   Crowded p95 is harder to predict: the n² floor (4.9 ms of the 5.0 ms median at 84)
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

Kept in the benchmark as it is, and **not fixed** (design record, risk 21). In crowded-256,
6 of 256 agents never arrive. There is no clearance violation (minimum 1.924 m) and no
`UnavoidableConflict`; the agents stop, go `Waiting`, flip side, and end `Blocked` with
`host_assist` for the rest of the 180 s (705.05 agent-seconds blocked). Verbatim:

    outcome          FAIL: arrived 250 of 256; min swept gap 1.924 m (agent 1005, agent 1011, t=14.30 s), required 1.00 m
                     agent-agent 1.924 m (agent 1005, agent 1011, t=14.30 s); obstacle 3.318 m (agent 1020, obstacle 1, t=23.68 s)
                     blocked 705.05 agent-s, waiting 107.30 agent-s, host assist asked on 14101 agent-ticks, peak speed 13.300 m/s, peak acceleration 1.8000 m/s^2; state hash a966e3adb3407c0d
      FAILED arrival: agent 1005 did not finish: 185.986 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1011 did not finish: 149.863 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1033 did not finish: 96.920 m from its finish at 0.004 m/s when the run ended
      FAILED arrival: agent 1046 did not finish: 91.305 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1098 did not finish: 4.193 m from its finish at 0.000 m/s when the run ended
      FAILED arrival: agent 1100 did not finish: 3.688 m from its finish at 0.000 m/s when the run ended
      first Blocked order: agent 1098 at 56.65 s (reason stalled, limited by agent 1033)

All six are members of team A, the School group, and all are stopped inside or just
behind the block of berths.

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

Agent counts tried in the crowded scene, one run each: 30 and 84 pass (the tables), 90 and
92 pass, 86, 88, 96, 128, 130, 160, 200 and 256 fail the same way with 2 to 9 agents
stranded. It is not a matter of the 4-wide column fitting the lane: 86 to 128 fly 3 wide.
Whether a given count strands anybody depends on who is delayed in the crossing. Flown
again on the merged code: 30, 84, 90 and 92 pass; 86 and 88 strand 2, 96, 128, 130 and 200
strand 3, 256 strands 6 and 160 strands 9.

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
flown here.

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
