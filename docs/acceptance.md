# Acceptance evidence

What was run, with which command, and what it printed. Every output line on this page was
compared again, line for line, with a fresh run of the code at the commit that last changed this
page, with g++ 13.3.0, Release, on Linux x86-64. clang++ 18.1.3 prints the same lines, state
hashes included, for every case. Wall-clock lines are left out
because they vary. The cases are those of [brief/Acceptance.md](brief/Acceptance.md).
A state hash covers `Memory`, so it changes with `memory_version`: those here are of version 9, the
ones in [design.md](design.md) and [benchmark.md](benchmark.md) of the versions before 7. Between
versions 6 and 7, between 7 and 8, and between 8 and 9, every other line of A01 to A05 was the same, the
hash of the commands included.

The verdicts come from the reference host ([host/README.md](../host/README.md)), not from the
library:

- Physics at 60 Hz, coordination at 20 Hz. Each drone is moved by its pilot's bounded
  acceleration. No velocity is written anywhere.
- **Clearance is swept, on the realised trajectories**, along every physics substep chord and
  including the final hold, by a checker that shares no code with the library's own sweep.
- Speed and acceleration peaks are recomputed from consecutive recorded states.
- The intruder is absent from the snapshot until the tick it appears. No future data is used.
- The runner exits nonzero when any assertion of any run fails.

What passing does not show is in [limitations.md](limitations.md), and briefly under each case.

## Summary

| Case | Result | Command | ctest name |
|---|---|---|---|
| A01 school, baseline | **Pass** | `flightweave_school` | `acceptance.a01_school_baseline` |
| A01 school, crossing | **Pass** | `flightweave_school --crossing --shift auto` | `acceptance.a01_school_crossing` |
| A01 through JetSelect | **Pass** | `flightweave_school_jetselect --crossing --shift auto` | `acceptance.a01_school_jetselect_baseline`, `acceptance.a01_school_jetselect_crossing` |
| A02 weaker member | **Pass** | `flightweave_school --case a02` | `acceptance.a02_weak_member` |
| A03 encounters | **Pass** | `flightweave_school --case a03` | `acceptance.a03_encounters` |
| A04 membership, moving home | **Pass** | `flightweave_school --case a04` | `acceptance.a04_membership_moving_home` |
| A05 replay, bad inputs | **Pass** | `flightweave_school --case a05` | `acceptance.a05_replay_bad_inputs` |
| B01 rotating socket | **Pass** | `flightweave_school --case b01` | `acceptance.b01_rotating_socket` |
| B01 through JetSelect | **Pass** | `flightweave_jetselect_tests "jetselect docking: B01"` | `jetselect docking: B01` |
| B02 assignment and contention | **Pass** | `flightweave_school --case b02` | `acceptance.b02_assignment_contention` |
| Benchmark, 2 ms p95 at 84 agents | Sparse **met** (0.70 ms), crowded **missed** (4.6 ms) | `flightweave_benchmark` | see [benchmark.md](benchmark.md) |

Build, then run everything:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure      # everything
ctest --test-dir build -L acceptance            # the acceptance flights only
```

Full suite with every option on (JetSelect example and benchmark), no compiler warning in
any of the three builds. With the default options it is 672 tests, eight of them acceptance
flights, fifteen flights of the crowded benchmark scenes (`-L crowded`; seven of them labelled
`slow`), four that hold the results of 35 flights by hash (`-L state_hashes`, one of them `slow`)
and 28 the
engine-free tests of the Unreal boundary, which are on by default
(`-DFLIGHTWEAVE_BUILD_UNREAL_TESTS=OFF` leaves them out). The other 30 are the 27 tests of the
JetSelect example, its two acceptance flights and `benchmark.smoke`:

```
g++ 13.3.0, Release      100% tests passed, 0 tests failed out of 702   (acceptance: 10 tests)
clang++ 18.1.3, Release  100% tests passed, 0 tests failed out of 702   (acceptance: 10 tests)
g++ 13.3.0, Release, -fsanitize=address,undefined -fno-sanitize-recover=all
                         100% tests passed, 0 tests failed out of 672   (acceptance: 8 tests)
```

**One docking flight in the suite is a known failure** and is expected to fail there in one stated
way: seed 138 of the crowd, 6 ticks of `UnavoidableConflict`. It is no acceptance case, and no rule
of the checker is broken in it. More of it is in
[design-b.md](design-b.md#15-known-risks).

The first two have every option on. The sanitizer
build is the one CI makes, with g++ in place of Clang (whose sanitizer runtime is not installed
here) and the default options; it took 16 and 26 minutes to test with `-j4`, on a machine shared with other work, and reports nothing.

With Visual Studio or another multi-configuration generator leave out `-G Ninja`, build with
`cmake --build build --config Release` and test with `ctest --test-dir build -C Release`
(without `-C` such a tree does not find the test programs and reports tests as `Not Run`); the binaries are then in
`build\examples\Release\`. See the [README](../README.md#build-and-test).

All commands below are run from the repository root; the binaries are in `build/examples/`. The
seed, 47031, is in `fixtures/school.json` and is printed by every run.

## For the first review

### The 30-drone headless run

```sh
build/examples/flightweave_school --crossing --shift auto --trace out/school.csv
```

```
flightweave 0.1.0, reference host; compiler gcc 13.3.0; fixed step 1/60 s, coordination 1/20 s

--- baseline (no crossing) ---
scenario        school.json
coordinator     flightweave::step
seed            47031    physics 60 Hz, coordination 20 Hz
crossing        off
min swept gap   3.105 m (agent 106 vs agent 112, t=23.750 s, tick 1426); required 1.000 m
  agent-agent   3.105 m (agent 106 vs agent 112, t=23.750 s, tick 1426)
  obstacle      4.249 m (agent 109 vs obstacle 901, t=23.432 s, tick 1406)
  intruder      none
arrived         30 of 30, last at 54.883 s
peak speed      13.3000 m/s (agent 106, t=30.900 s)
peak accel      1.8000 m/s^2 (agent 101, t=6.250 s)
saturation      0 agent physics ticks
blocked time    0.000 agent-s; waiting 0.000 agent-s; host assist asked on 0 agent-ticks
tracking error  0.1379 m at most (agent 108)
slot changes    0
status counts   valid=32940
state hash      30d00646c418e2a7
result          PASS

--- intruder swept through the baseline paths ---
nominal schedule  min gap -1.131 m (agent 106, t=33.612 s); required 1.000 m: the baseline would have been hit, so the crossing run exercises avoidance
intercepting shift +0.6167 s: min gap -3.197 m (agent 106, t=33.846 s), 1 baseline agent(s) inside the required gap

--- crossing, nominal schedule ---
scenario        school.json
coordinator     flightweave::step
seed            47031    physics 60 Hz, coordination 20 Hz
crossing        on (shift 0.000 s)
min swept gap   3.048 m (agent 104 vs agent 110, t=39.067 s, tick 2345); required 1.000 m
  agent-agent   3.048 m (agent 104 vs agent 110, t=39.067 s, tick 2345)
  obstacle      4.249 m (agent 109 vs obstacle 901, t=23.432 s, tick 1406)
  intruder      4.773 m (agent 111 vs intruder 902, t=33.128 s, tick 1988)
arrived         30 of 30, last at 54.883 s
peak speed      13.2867 m/s (agent 104, t=20.750 s)
peak accel      1.8000 m/s^2 (agent 101, t=6.250 s)
saturation      0 agent physics ticks
blocked time    0.000 agent-s; waiting 0.000 agent-s; host assist asked on 0 agent-ticks
tracking error  0.1399 m at most (agent 110)
slot changes    0
status counts   valid=32940
state hash      a7922933be8831f4
result          PASS

note: the nominal crossing already intercepts the baseline; no shifted run is needed

overall         PASS (2 runs)
```

Each run takes about 0.9 s of wall time. `run time 54.883 s simulated (3293 physics ticks, 1098
coordination ticks, 0 rejected)` in both.

Against the brief's thresholds:

| Requirement | Measured |
|---|---|
| All 30 finish within 90 s, within 1 m, below 0.15 m/s for the final 2 s | 30 of 30, last at 54.883 s |
| At least 1 m swept surface clearance, hold included | 3.105 m; 3.048 m with the intruder |
| Speed at or below 14 m/s | 13.3000 m/s |
| Acceleration at or below 2 m/s² | 1.8000 m/s² |
| The crossing must exercise avoidance | Swept through the baseline paths the intruder comes to −1.131 m of agent 106: it would have hit. With avoidance, nothing comes nearer to it than 4.773 m |
| No future data | The intruder appears at 22 s. Until 23.200 s every order equals the baseline's |

"Tracking error" here is the distance of a holding drone from the point it keeps, 0.14 m of the
0.75 m the hold allowance certifies. All 32,940 decisions of each run were made in tier 0.

### The trajectory plot

```sh
python3 tools/plot_trace.py out/school.baseline.csv docs/img/a01_baseline.svg
python3 tools/plot_trace.py out/school.csv docs/img/a01_crossing.svg
```

A locked wide view with equal scales: the XY and YZ projections, speed against time, and the
smallest realised swept gap against time. One polyline per id. The plots here were made with
`--max-points 150` and a `--title`.

![A01 baseline](img/a01_baseline.svg)

![A01 with the crossing intruder](img/a01_crossing.svg)

What to look for: the school spreads round the obstacle on every side and regroups; every id is one
continuous line; the speed curves rise, cruise and brake together, with the braking beginning at
about 35 s; the gap strip never comes near the dashed 1 m line.

**The response to the intruder is local.** Comparing each drone's path in the two runs, at the
same instants:

| Largest distance between a drone's two paths | Drones |
|---|---|
| More than 1 m | 5: agent 106 (7.289 m), 104 (3.833 m), 111 (2.554 m), 112 (1.969 m), 110 (1.814 m) |
| 0.1 m to 1 m | 7 |
| Less than 0.1 m | 18 |

Agent 106 is the one the intruder would have hit. 111 passes nearest to it. 112, 104 and 110 are
their neighbours.

### One reproducible difficult encounter

Two drones head-on with exactly zero miss distance, closing at 16 m/s, each bound for where the
other started. Nothing in the geometry says which side to pass on.

```sh
build/examples/flightweave_school --builtin head-on \
    --trace out/headon.csv --debug out/headon.dbg.csv
python3 tools/plot_trace.py out/headon.csv docs/img/a03_head_on.svg
```

```
scenario        head-on pair
seed            47031    physics 60 Hz, coordination 20 Hz
min swept gap   4.521 m (agent 1 vs agent 2, t=9.229 s, tick 554); required 1.000 m
arrived         2 of 2, last at 27.767 s
peak speed      8.7658 m/s (agent 1, t=8.600 s)
peak accel      1.8000 m/s^2 (agent 1, t=1.600 s)
blocked time    0.000 agent-s; waiting 0.000 agent-s; host assist asked on 0 agent-ticks
status counts   valid=1112
state hash      f68b80c96f30bfc4
result          PASS
```

The ticks to look at, in `out/headon.dbg.csv` (coordination ticks, 0.05 s each):

| Tick | Time | What happens |
|---|---|---|
| 0 | 0.000 s | Both fly their preference, straight at each other. The pair is 160 m apart |
| 25 | 1.250 s | Agent 1, the lower id, is first ordered sideways: (0.235, 0.775, −0.458) m/s², reason `avoiding an agent`, candidate 8 |
| 36 | 1.800 s | Agent 2 first turns the other way: (−0.156, −0.751, −0.496) m/s². On the same tick agent 1's row says what flying its preference would do: closest approach in 7.420 s at a gap of −5.714 m, turned down by the intent check. The manoeuvre it chose is predicted to keep 4.858 m; 1.500 m is required |
| 554 (physics) | 9.229 s | Closest approach, realised: 4.521 m |

Neither drone slows down for the other: both arrive at 27.767 s, the time an unobstructed flight
takes. All 1,112 decisions are tier 0. Flown twice, and with the input arrays shuffled every
tick, the state hashes and per-id commands are identical (case A03 below).

![A03 head-on](img/a03_head_on.svg)

The plot's view is fixed for the school's direction of travel, so this pair, which flies along X,
appears as a narrow upright panel. The pair is not a mirror image: the lower id moves first and
further (5.840 m from its line against 5.528 m).

### What the weakest drone did

A02: the same scene with agent 107 limited to 0.5 m/s² for both acceleration and braking, a
quarter of the others' 2 m/s².

```sh
build/examples/flightweave_school --weak 107:0.5 --deadline 150 --per-agent \
    --agent 107 --trace out/w107.csv --debug out/w107.dbg.csv
```

```
--- agent 107, baseline: at 0.50 m/s^2 against the same run at full ability ---
                                              full ability (A01)    limited (A02)
  selected cruise speed, largest, m/s         13.300                7.746
  realised peak speed, m/s                    13.226                7.745
  realised mean speed while moving, m/s       9.760                 5.304
  realised peak acceleration, m/s^2           1.800                 0.450
  last at 98 % of its peak speed, s           35.600                62.750
    distance from its berth then, m           87.181                95.696
  arrival (hold complete), s                  53.967                101.117
  latest arrival of the other 29, s           54.883                56.183
  furthest behind the school's median, m      0.000                 225.581
  path length, m                              506.376               523.864
  smallest swept gap, m                       3.264 (agent 113)     3.188 (agent 101, t=5.125 s)
  school's smallest swept gap, m              3.105                 3.106
```

(That table is printed by `--case a02`.) In its own debug file, tick by tick:

| Time | What 107 does |
|---|---|
| 0 s | Reason `speed cap` from the first tick: it chooses 7.746 m/s for itself, from the length of its leg and its own braking. Nobody told it to fly slower |
| 1 s to 4 s | Its lane-mate 101 is named as the limiter while the faster drones pull away. Smallest gap of the flight, 3.188 m, at 5.125 s |
| 6.7 s, 490 m out | Phase and reason `detour`, and they stay so until 78.8 s but for two seconds at the obstacle. The others will hold their berths before it gets there, and 101's, 12 m short of its own in the same lane, closes its straight line: it steers for the way round taken berths (design record 4.3), under the school, to come up into its berth from below |
| 20.9 s to 43.5 s | Round the obstacle, alone; until 23.1 s its reason is `avoiding an obstacle`, on and off the phase `avoid`, then `detour`. Nearest to it at 41.88 s, 4.494 m |
| 62.75 s, 95.7 m out | It begins to slow. At full ability it did so 87.2 m out |
| 78.85 s to 92.7 s | Up beneath its berth, with its neighbour 113 as the limiter (4.174 m at 91.7 s). `Stop` orders in force from 80.85 s to 84.9 s, 12.4 m to 11.6 m from the berth. It passes the parked 101 at 6.513 m (78.35 s) and ends 5.43 m from it, berth beside berth |
| 90.2 s | `braking to arrive` |
| 99.8 s | `Hold`. Arrival counted at 101.117 s, of 150 s allowed |

All 2,023 of its decisions are `Valid` and tier 0. It never exceeds 0.4500 m/s². It is never
`Waiting` or `Blocked`, and no drone that had already arrived was moved more than 0.0526 m from
its berth. The other 29 are in by 56.183 s, 1.3 s later than without a weak member.

![A02, agent 107 highlighted](img/a02_agent_107.svg)

The speed panel shows it: 107 on the lower curve, the school above. The gap panel shows 107's own
smallest gap (heavy line) dipping at the start beside 101, at the obstacle, and twice at the end,
where it passes under the parked 101 and comes up beside 113 into its berth.

## A01 through JetSelect

Every drone is a rigid body from `fixtures/hardware.json` (4500 kg, 16 trim jets, the main engine
disabled), moved only by the nozzle forces jetselect returns. Coordination, snapshot, checker and
thresholds are the reference host's. jetselect at `545b50dc4428a94191fae0e29b6f864b791f1b18`.

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DFLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE=ON
cmake --build build
build/examples/jetselect/flightweave_school_jetselect --crossing --shift auto
```

Baseline:

```
min swept gap   3.105 m (agent 106 vs agent 112, t=23.750 s, tick 1426); required 1.000 m
arrived         30 of 30, last at 54.883 s
peak speed      13.3000 m/s (agent 106, t=31.400 s)
peak accel      1.8000 m/s^2 (agent 129, t=4.550 s)
saturation      0 agent physics ticks
state hash      905718e07765ba65
result          PASS
bodies          30 rigid bodies, 98790 jetselect::step calls (one per body per physics tick; 0 ticks without one)
jetselect status ok=98790 saturated=0 underactuated=0 iteration limit=0 invalid input=0
tracking        2.274e-13 m from the reference motion at most (agent 125; tolerance 0.250 m); velocity 5.498e-15 m/s from the setpoint at most (agent 106)
station (Hold)  0.1379 m from the point to keep at most (agent 108), 0.276 position tolerances (certified: 1.50)
acceleration    realised 1.800000 m/s^2 at most (agent 129); asked of jetselect 1.800000 m/s^2 at most; force error 1.031e-11 N at most
attitude        1.006e-16 deg from the attitude to keep at most; 1.384e-17 rad/s at most
main engine     0.000000 N at most (inhibited: Availability::Disabled)
trim jets       throttle 0.2360 at most (agent 117); impulse 5.076e+06 N s, propellant 1208.52 kg over all bodies
reference host  the same run with point masses: arrived 30 of 30, last at 54.883 s, min swept gap 3.105 m; positions differ by 4.052e-11 m at most (agent 109, t=36.067 s) over 3294 common ticks
```

Crossing:

```
min swept gap   3.048 m (agent 104 vs agent 110, t=39.067 s, tick 2344); required 1.000 m
  intruder      4.773 m (agent 111 vs intruder 902, t=33.128 s, tick 1988)
arrived         30 of 30, last at 54.883 s
saturation      0 agent physics ticks
state hash      744c0aa215f15f68
result          PASS
jetselect status ok=98790 saturated=0 underactuated=0 iteration limit=0 invalid input=0
station (Hold)  0.1399 m from the point to keep at most (agent 110), 0.280 position tolerances (certified: 1.50)
trim jets       throttle 0.2389 at most (agent 112); impulse 5.103e+06 N s, propellant 1215.04 kg over all bodies
reference host  the same run with point masses: arrived 30 of 30, last at 54.883 s, min swept gap 3.048 m; positions differ by 3.997e-11 m at most (agent 109, t=34.117 s) over 3294 common ticks
overall         PASS (2 runs)
```

Attitude fixed, the big engine inhibited, the scene limits as guidance caps, actual forces
integrated: as the brief asks. The recorded tracking error is 2.3e-13 m and there is no
saturation. That is with a perfectly known body; what a wrong mass or weak jets do is in
[limitations.md](limitations.md#wrong-mass-and-weak-thrusters). The mapping from order to
jetselect command is in [design.md](design.md#8-order-kinds-and-jetselect) and
[examples/jetselect/README.md](../examples/jetselect/README.md).

## A02

```sh
build/examples/flightweave_school --case a02 --out out/a02
```

Three limited flights (baseline, crossing, and a crossing re-timed to meet agent 107), each beside
the same run at full ability.

```
--- A02 baseline, agent 107 limited ---
min swept gap   3.106 m (agent 106 vs agent 112, t=23.750 s, tick 1426); required 1.000 m
arrived         30 of 30, last at 101.117 s
status counts   valid=60690
state hash      3cf9dcb276f8a562
result          PASS
--- A02 crossing, agent 107 limited ---
min swept gap   3.106 m (agent 106 vs agent 112, t=23.750 s, tick 1426); required 1.000 m
  intruder      4.746 m (agent 111 vs intruder 902, t=33.127 s, tick 1988)
arrived         30 of 30, last at 101.117 s
state hash      778225a6183ae57b
result          PASS
--- A02 crossing, intruder timed to meet agent 107 ---
  intruder      19.031 m (agent 107 vs intruder 902, t=59.797 s, tick 3588)
arrived         30 of 30, last at 101.117 s
state hash      790485eb8e636f8c
result          PASS
  ok    [a02 limits] baseline, agent 107 never exceeded 0.50 m/s^2: realised peak 0.4500
  ok    [a02 slower] baseline, agent 107 flies slower: selected 7.746 against 13.300 m/s, realised peak 7.745 against 13.226 m/s
  ok    [a02 brakes earlier] baseline, agent 107 begins to slow 95.696 m from its berth, against 87.181 m at full ability
  ok    [a02 falls behind] baseline, agent 107 arrives at 101.117 s, after the rest of the school (56.183 s) and after its own 53.967 s at full ability
  ok    [a02 safely] baseline, agent 107 keeps 3.188 m at least (required 1.000 m)
  ok    [a02 no rescue] baseline: nobody Blocked (0.000 agent-s), no host assistance (0 ticks), no unavoidable conflict (0); waiting 0.000 agent-s
  ok    [a02 tiers] baseline: 0 agent-ticks decided in tier 3 or 4 (none is the design's claim)
case            A02 weaker member: PASS (0 failed assertion(s))
```

The crossing run prints the same assertions with the same figures for agent 107.

**Not shown:** the weak member's own avoidance of the vessel. The intruder's track never comes
nearer than 19.031 m to the path 107 flies, whatever the schedule, so 107 does not have to give
way to it. The track was not moved: that would be shaping the scene to the test. On the nominal
schedule the rest of the school does have to avoid it (−1.048 m without avoidance).

## A03

```sh
build/examples/flightweave_school --case a03 --out out/a03
```

Two drones of radius 3.3 m at (−80, 0, 0) and (+80, 0, 0), ±8 m/s, destinations exchanged. The
brief gives no limits for this case; the school's are used (14 m/s, 2 m/s²).

| Scene | Smallest swept gap | Arrival (alone: 27.767 s) | State hash |
|---|---|---|---|
| Head-on, both cooperating | 4.521 m | 27.767 s both | `f68b80c96f30bfc4` |
| Second body ballistic, not participating | 4.681 m | 27.900 s | `74ae3fb5d3dbfb38` |
| Vertical (axes permuted), both cooperating | 4.531 m | 27.867 s and 27.767 s | `76fd93f3b1ee99c4` |
| Third permutation, both cooperating | 4.534 m | 27.867 s and 27.767 s | `9ac234bc99e5debd` |
| Vertical, ballistic | 4.681 m | 27.900 s | `97410cc88a2fc2af` |
| Third permutation, ballistic | 4.681 m | 27.900 s | `3acd0248b0d8d1ee` |

In each: blocked 0.000 s, waiting 0.000 s, no host assistance, and

```
  ok    [determinism] head_on, flown twice: 1667 physics ticks and 556 coordination ticks compared, state hashes and per-id commands identical
  ok    [determinism] head_on, input arrays shuffled every tick: 1667 physics ticks and 556 coordination ticks compared, state hashes and per-id commands identical
```

The deliberately unavoidable version, starting at ±5 m, is excluded from the collision-free
metric as the brief says:

```
  ok    [a03 unavoidable] the first decision (coordination tick 0) committed
  ok    [a03 unavoidable] agent 1, FIRST decision: status "unavoidable conflict", reason "invariant lost", order velocity with acceleration (0.000, 1.549, -0.917) m/s^2 (|a| 1.8000, cap 1.8000), time to violation 0.100 s, host assistance asked
  ok    [a03 unavoidable] agent 2, FIRST decision: status "unavoidable conflict", reason "invariant lost", order velocity with acceleration (-0.000, -0.992, 1.502) m/s^2 (|a| 1.8000, cap 1.8000), time to violation 0.100 s, host assistance asked
  ok    [a03 unavoidable] the recovery orders end the conflict: it is reported on 46 agent-ticks and never again, nobody is called Blocked on the way back, and both reach their finish
case            A03 encounters: PASS (0 failed assertion(s))
```

The bodies overlap by 5.922 m in that scene, as it intends. The case asserts the status on the
first decision, the bounded order, determinism and the recovery. It does not assert clearance.

**Not shown:** exact mirror symmetry. Symmetry is broken by id: the lower id decides first and
moves first. With the two ids exchanged the pair also passes clear (4.506 m) and it is again the
lower id that moves first. The permuted scenes are not mirror images of the first either.

## A04

```sh
build/examples/flightweave_school --case a04 --out out/a04
```

The brief gives this case no numbers, so the mission is the reference host's own
(`host/mission.h`): six escorts (201 to 206) on a leader moving at 6 m/s; four are sent to a
moving target; one joins and one leaves the same group in the same tick; the target changes its
velocity by 3.3 m/s; all are recalled to the leader's present track; a second swarm (301 to 306)
flies through the formation.

```
run time        120.000 s simulated (7200 physics ticks, 2400 coordination ticks, 0 rejected)
min swept gap   3.204 m (agent 303 vs agent 305, t=39.867 s, tick 2393); required 1.000 m
  same group    3.204 m (agent 303 vs agent 305, t=39.867 s, tick 2393)
  cross group   4.766 m (agent 201 vs agent 204, t=11.928 s, tick 716)
  vessel        4.687 m (agent 301 vs vessel 900, t=30.092 s, tick 1806)
orders          28800 for 28800 agent-ticks (one per active agent per committed tick)
membership      10 changes, all reported as planned; 1 tick(s) with a join and a leave of one group
arrived         12 of 12 on their final stations, last at 99.433 s
track change    target changed its velocity by 3.300 m/s at t=45.000 s with 3 agents on station: furthest off 6.844 m (agent 205), all back on station after 11.383 s
peak accel      1.8000 m/s^2 (agent 305, t=6.167 s)
largest step    0.2544 m in one physics step
saturation      45 agent physics ticks
blocked time    0.000 agent-s; waiting 0.000 agent-s; host assist asked on 0 agent-ticks
status counts   valid=28785 limited authority=15
state hash      22a2885e9feeaf6b (Memory), commands 5fe32239c876ab3c
result          PASS
  ok    [a04 cross-group] smallest swept gap between an escort and the second swarm 5.515 m (agent 202 vs agent 302, t=27.881 s); required 1.000 m
  ok    [a04 cross-group] the encounter is real: flown without seeing each other, the two swarms would have come to -3.819 m (agent 201 vs agent 305, t=29.730 s)
  ok    [a04 cross-group] orders name a member of another group as what limits them on 485 agent-ticks (an escort limited by the second swarm: yes; the second swarm limited by an escort: yes)
  ok    [a04 no pose jump] largest displacement in one physics step 0.2544 m at a peak speed of 15.2619 m/s (0.2544 m per step)
  ok    [a04 moving home] all six escorts end on their stations on the leader, holding relative to it (Hold anchored to contact 900, target and rest velocity the leader's (6.000, 0.000, 0.000) m/s); slowest of them in the reference frame 6.0000 m/s, not zero
  ok    [a04 determinism] input arrays shuffled every tick: 2400 coordination ticks compared, commands and Memory hashes identical
case            A04 membership and moving home: PASS (0 failed assertion(s))
```

**Not shown:** a rotating frame, an agent or a `Traffic` contact as the leader, escorts without
slots. **Weaker than it sounds:** the target's velocity step pushes the agents on station 6.844 m
off for 11.4 s, with pilot saturation. Clearance holds; that is tracking performance.

## A05

```sh
build/examples/flightweave_school --case a05
```

```
  ok    [a05 replay] saved at 12.000 s (physics tick 720) and restored into a second host
  ok    [determinism] restored run against the run it was saved from: 2574 physics ticks and 859 coordination ticks compared, state hashes and per-id commands identical
  ok    [a05 replay] final state hash of the restored run 30d00646c418e2a7, of the reference run 30d00646c418e2a7
  ok    [determinism] agent, group and contact arrays shuffled every tick: 3294 physics ticks and 1098 coordination ticks compared, state hashes and per-id commands identical
  ok    [determinism] driven from a 24 Hz render loop: 3294 physics ticks and 1098 coordination ticks compared, state hashes and per-id commands identical
  ok    [determinism] driven from a 60 Hz render loop: 3294 physics ticks and 1098 coordination ticks compared, state hashes and per-id commands identical
  ok    [determinism] driven from a 144 Hz render loop: 3294 physics ticks and 1098 coordination ticks compared, state hashes and per-id commands identical
  ok    [a05 origin shift] frame moved before the run: largest difference between the relative paths 2.517e-08 m (agent 124, t=24.750 s) over 3294 ticks; tolerance 1.000e-06 m
  ok    [a05 origin shift] frame moved in flight: largest difference between the relative paths 2.831e-08 m (agent 109, t=27.050 s); tolerance 1.000e-06 m
case            A05 replay and bad inputs: PASS (0 failed assertion(s))
```

The origin was moved by (100000, −200000, 30000) m. Bad inputs, each given to the library in the
middle of the flight, at 12 s:

| Input | Outcome |
|---|---|
| Duplicate ids; `dt` zero, negative, NaN or changed; NaN in a position; infinite velocity; NaN in an obstacle; NaN in the group's frame; a frame revision the Memory was never rebased to | **Rejected**, `invalid input`, no orders, Memory hash unchanged |
| Workspace bound for 8 agents; workspace not bound; 29 output slots for 30 agents | **Rejected**, `capacity exceeded`, `next == previous`, output untouched, and the result says what is required (30 agents, 97408 bytes) |
| An empty group added | Committed; all 30 orders equal those of the undamaged snapshot |
| Agent 103 names a group that is not there | Committed; its status is `missing target`, its order a coast. No target at the origin |
| The group's track invalid | Committed; 30 of 30 report a missing target, none is told to hold anything |
| Agents 101 and 102 at one point | Committed; all 30 orders finite; the two report `unavoidable conflict` with a coast and ask for host assistance |
| No agents at all | Committed, 0 orders |
| A single drone | Flies to its berth and holds it |

```
  ok    [a05 bad input] a rejected tick leaves Memory intact: after 10 rejected snapshots at 12 s the flight ends with state hash 30d00646c418e2a7 (reference 30d00646c418e2a7), 3294 ticks identical
  ok    [a05 bad input] three ticks rejected in flight (3): the orders in force carried the school, it arrives and keeps 3.276 m
  ok    [a05 bad input] target lost for 2 s: 1200 agent-ticks report a missing target (40 ticks x 30 agents), every agent kept on toward its berth meanwhile (the least gained 24.901 m), smallest swept gap 3.157 m, arrived 30 of 30 by 54.883 s
```

**Not shown:** duplicate contact ids against the live run (the baseline has one contact). The
origin-shift tolerance held with a wide margin in this scene; nothing guarantees that no discrete
choice flips in another.

## B01: rotating socket

```sh
build/examples/flightweave_school --case b01
```

```
B01: ok, 61.00 s
  1: station -1.00, entry 17.75 (2), ready 31.95, latched 37.00, granted 47.00, let go 47.05, left 50.95; turned back 0, conflicts 0, tier 0, nearest 11.67 m; transit, no goal
  checker: 3660 steps, 0 violations
  least gaps: agents inf m, vessels 1.028 m, hulls 0.143 m; nearer than the full gap for 15.88 s
  in the funnel: least room 0.0500 m, largest tilt 0.000 deg, closing 0.500 m/s
  while ready (101 ticks): 23.8 mm, 22.7 mm/s, 0.000 deg, 0.000 deg/s
  peaks: 5.048 m/s, 1.8000 m/s^2, 0.3000 rad/s, 0.5000 rad/s^2
  orders cut at 385 ticks: 0 broke a rule, 0 left the funnel, 0 touched; least room 0.0502 m, hulls 0.143 m, longest inside 1.85 s
  ok    socket velocity at t = 0 is (3, 1, 0) m/s, off by 0.000000000000000
  ok    the shoe, offset included, follows the socket down its funnel; ready at 31.95 s
  ok    ready only after 0.5 s within 5 cm, 0.05 m/s, 1 degree, 0.5 degrees/s; at most 23.8 mm, 22.7 mm/s, 0.000 degrees, 0.000 degrees/s on 101 ticks
  ok    without the host's acknowledgement it stays ready and flies: latched by the host at 37.00 s, 5.05 s after it was ready
  ok    it is let go only when the way out is clear: granted at 47.00 s, let go at 47.05 s
  ok    at unlock the shoe keeps V + w x r of the socket, off by 0.000000000000000 m/s
  ok    it is outside again at 50.95 s; no rule broken in 3660 steps, no conflict
  ok    orders cut at each of 385 ticks from entry to latch: 0 flights broke a rule
overall         PASS
```

The brief's sentences, one `ok` line each. The vessel is a sphere of 10 m at identity orientation,
v = (3, 0, 0) m/s, w = (0, 0, 0.1) rad/s, the socket at (10, 0, 0) m. The drone (3.3 m sphere, shoe
offset from the centre, 1.8 m/s², 0.3 rad/s) starts at rest at (80, 30, 20) m. The checker
(`host/docking_check.h`) sees the truth at 60 Hz and takes only the claim "ready" from the library. Then
the same flight is flown 385 times more, with all orders stopped at one tick after another
from entry to latch, for 15 s each.

"Nearer than the full gap for 15.88 s" is as it must be: a shoe cannot reach a socket on a sphere and keep 1 m from it.
The rule the checker applies there, funnel, tilt and closing speed, is in
[design-b.md](design-b.md#12-how-b01-and-b02-are-flown-and-judged). `station -1.00` says that it
went in on the tick it arrived on station.

**Not shown:** hull contact other than between two boxes and a sphere; a vessel that
accelerates (a scene in the suite, no acceptance case); measurement noise (likewise).

## B02: assignment and contention

```sh
build/examples/flightweave_school --case b02
```

```
B02: ok, 97.55 s
  11: station -1.00, entry 16.45 (2), ready 87.45, latched 87.50, granted -1.00, let go -1.00, left 53.25; turned back 0, conflicts 0, tier 0, nearest 10.48 m; inactive, not guided
  12: station -1.00, entry 16.85 (1), ready 47.15, latched 47.20, granted -1.00, let go -1.00, left -1.00; turned back 0, conflicts 0, tier 0, nearest 10.48 m; inactive, not guided
  13: station -1.00, entry 54.55 (1), ready 84.80, latched 84.85, granted -1.00, let go -1.00, left -1.00; turned back 0, conflicts 0, tier 0, nearest 10.48 m; inactive, not guided
  14: station -1.00, entry 17.45 (1), ready 53.00, latched 53.05, granted -1.00, let go -1.00, left -1.00; turned back 0, conflicts 0, tier 0, nearest 10.48 m; inactive, not guided
  15: station -1.00, entry -1.00 (0), ready -1.00, latched -1.00, granted -1.00, let go -1.00, left -1.00; turned back 0, conflicts 0, tier 0, nearest 64.03 m; hold, braking to arrive
  16: station -1.00, entry -1.00 (0), ready -1.00, latched -1.00, granted -1.00, let go -1.00, left -1.00; turned back 0, conflicts 0, tier 0, nearest 67.08 m; hold, braking to arrive
  checker: 5853 steps, 0 violations
  least gaps: agents 3.397 m, vessels 1.041 m, hulls 0.166 m; nearer than the full gap for 128.30 s
  in the funnel: least room 0.0734 m, largest tilt 0.000 deg, closing 0.500 m/s
  while ready (4 ticks): 27.7 mm, 24.6 mm/s, 0.000 deg, 0.000 deg/s
  peaks: 5.126 m/s, 1.8000 m/s^2, 0.0215 rad/s, 0.5000 rad/s^2
  ok    every answer of assign(): no seat twice, nobody twice, the same in any order of its input, who is latched stays
  ok    asked again after 1 s it moves nobody
  ok    12 is pinned to seat 2 and docks there
  ok    16 is not eligible and gets no seat
  ok    seat 3 is occupied: assign() names it as missing, and the group is reported not ready
  ok    13 waits for it outside the corridor, SocketTaken on 800 ticks
  ok    seat 3 is free at 40 s: 13 goes in at 54.55 s and is latched at 84.85 s
  ok    11 is called back 0.10 m before the seat at 45.25 s, outside 8.05 s later, no rule broken
  ok    four different seats are filled at 87.50 s
  ok    no conflict on any tick
overall         PASS
```

Six drones, 11 to 16; four required seats on the cassette, which moves at 3 m/s and turns at
0.02 rad/s; 12 is pinned to seat 2; 16 lacks the trait. Seat 3 is occupied from outside until 40 s.
11 is called back at 0.10 m, free again for `assign()`, and gets the seat a second time.
This scene sets `Config::docking.withdraw_speed` to 1.5 m/s. At the default of 1 m/s the way out takes
11.85 s, which misses the 10 s the design sets for it; the brief sets no time.

15 and 16 got no seat. They end on their slots, 64 and 67 m from the vessel, which turns.

**Not shown:** more than one vessel (in the random crowd of the suite), and latches that fail.

## The summary fields the brief asks for

| Field | Where |
|---|---|
| Seed, run time, minimum swept gap and the ids involved, arrival count and time, saturation ticks, blocked time, peak acceleration, slot changes | Every run summary, as above. `--summary-json <file>` writes the same as JSON |
| First divergent tick on a replay failure | Printed by `--replay` and by the A05 case when a comparison fails |
| CSV traces: tick, id, group, phase, truth pose and velocity, chosen intent, achieved velocity, nearest conflict, authority limitation | `--trace <file>`; columns in `host/include/flightweave_host/trace.h` |
| One agent isolated without changing outcomes | `--agent <id>`; the state hash is unchanged |
| The library's own reasons | `--debug <file>`, one `AgentDebug` row per agent per coordination tick |
| Benchmark at 30, 84 and 256 agents, sparse and crowded | [benchmark.md](benchmark.md) |

The traces have no socket column. B01 and B02 print the life of every docking instead.
