# Acceptance tests

[Brief](README.md) · [Integration](Integration.md) · [school.json](school.json) · [hardware.json](hardware.json)

The numbers here are starting acceptance targets. The fixtures specify inputs and expected invariants. No swarm implementation or performance result is implied.

## A · Free flight

**A01 / The school.** Run school.json twice, first omitting the optional crossing, then enabling it. All 30 independent agents start at rest. Their finish points are destinations, with no prescribed intermediate path. The obstacle blocks every straight start-to-finish line. Positions for the optional intruder are relative to its appearance time. After appearing it maintains constant velocity and never yields. Do not use future event data in guidance.

- Step physics at 60 Hz, coordination at 20 Hz. First use a reference host with bounded acceleration. Repeat with the provided drone through JetSelect. For this run, keep attitude fixed, inhibit the big engine, treat the scene limits as guidance caps and integrate actual forces. Record any tracking error and saturation. No forced velocity writes.
- For each viable run all 30 agents must finish within 90 seconds, each within 1 m of its own finish, below 0.15 m/s for the same final two seconds. No contact, no skipped agent, no velocity reset. In the reference host keep speed at or below 14 m/s and acceleration magnitude at or below 2 m/s².
- Require at least 1 m surface clearance between any two spheres and against obstacles. Use a swept check, not just sampled endpoints. For relative motion along each substep chord, minimize the length of `r0 + t (r1 − r0)` for t in [0,1], subtract both radii and report the minimum. For nonlinear paths subdivide or bound curvature error. Include clearance during the last hold.
- Review a locked wide view. Look for a visible spread and regroup, one continuous trajectory per ID, early braking and stable route choices. Avoidance should be local. One side may be preferable when traffic is asymmetric. No required split ratio.
- The crossing run must actually exercise avoidance. Compare the baseline paths against the intruder swept through them. If there would have been ample clearance, add a documented second run shifting the intruder's crossing time to intercept the baseline. Keep the original result too.

**A02 / A weaker member.** Repeat A01 with agent 107 limited to 0.5 m/s² for both acceleration and braking, and a 150 s deadline. It must start braking earlier, slow down or fall behind safely. No teleporting to catch the formation. Compare its selected speed and realized gap with the baseline.

**A03 / Reciprocal and one-sided encounters.** Start two agents of radius 3.3 m at (−80,0,0) and (+80,0,0) with velocities (+8,0,0) and (−8,0,0) m/s. Exchange destinations. Repeat with the second object continuing ballistically as a nonparticipant. Require clearance and progress for each controlled agent, including exact head-on symmetry. Repeat with axes permuted so the encounter is vertical. Add a deliberately unavoidable version starting at ±5 m. Report imminent conflict on the first decision and a finite bounded recovery order. Exclude this last case from the collision-free metric.

**A04 / Membership and moving home.** Begin with six escorts around a moving reference. Split four toward a moving target, leave two on station, change target velocity and recombine on the original leader's current track. Pass a second swarm through the same region. Check stable IDs, one order per active agent, visibility of cross-group traffic, no pose jump and return to the correct moving home. Exercise joining and leaving in the same tick with deterministic resolution.

**A05 / Replay and bad inputs.** Save at 12 s and replay A01 to completion. Repeat with shuffled input arrays and 24, 60 and 144 Hz render loops. Compare canonical per-ID commands and state hashes on the same build. Shift the reference origin and compare relative paths within a documented tolerance. Exercise empty groups, a single drone, duplicate IDs, unknown targets, coincident centers, invalid dt, nonfinite data and insufficient workspace. No crash, NaN command, silently dropped neighbor or stale target at (0,0,0).

## B · Rendezvous

**B01 / Rotating socket.** A target at identity orientation translates at (3,0,0) m/s and spins at (0,0,0.1) rad/s. Its socket is at local (+10,0,0) m. At t=0 the socket velocity must be (3,1,0) m/s. Track the shoe, including its offset. Suggested readiness requires ≤5 cm position error, ≤0.05 m/s relative speed, ≤1° orientation error and ≤0.5°/s relative angular speed for 0.5 s. Require explicit host acknowledgement. At unlock, test that the departing point retains its local tangential velocity.

**B02 / Assignment and contention.** Supply six candidates and four distinct required seats, one pinned pair and one ineligible drone. Enforce unique matches, stable tie-breaking and no reassignment of locked members. Occupy one required seat externally. Report the missing seat and hold outside the corridor. Restore it and resume. Cancel an approaching drone before lock and verify a clear withdrawal.

## C · Installed engines

**C01 / The real cassette.** Use hardware.json. This is a normalized copy of the current Loom simulation proxy. Its aligned local axes match the Skate fit guide. Apply no gravity, use continuous fixed nozzles with zero minimum thrust and hold the mass constant throughout this check. Fuel flow may be recorded separately.

- An independent 4,500 kg drone has six-axis control on sixteen small jets. Its single 120 kN main must produce zero force in free flight. At initial latch and again after capture, both types must be off. Test a partial lock, duplicate lock, release and unlock.
- The 75,000 kg cassette and four locked units total 93,000 kg. Check the combined center and inertia against the file's expected values before calling JetSelect. Accept 1e−6 m center error and 1e−3 kg·m² absolute error per tensor entry.
- With the host released, produce **one** four-engine layout. The four force lines are at X = ±5 m, Y = ±5.55 m. Request 240 kN along +Z with zero torque. Require force error below 1 N and torque error below 1 N·m, per-outlet caps respected, each output mapped once. Then request coast and verify thrust below 0.001 N. Never use trim to satisfy an assembly command.
- With the same orientation there is 480 kN positive axial authority, zero reverse, zero lateral and zero yaw torque. Reject a fixed-attitude 53 m sideways transfer and a direct axial braking order as infeasible. The historical animation travels sideways. It cannot serve as evidence of a solved flight.
- Permute drone registration and verify physical mapping. Add a case with a rotated off-center engine on a different payload. Compare the sum of forces and moments about the combined center with the solver result. Inhibit one outlet to simulate a blocked plume.

**C02 / Two payloads.** Start with a synthetic transportable layout with demonstrated braking in both directions. Model two independent crews, one full and one empty load, and a host-issued single-occupancy approach. Each assembly gets its own pilot. Check both routes, hold outside the shared approach, exchange, unlock and resume free guidance toward separate moving homes. This integration test can use mock hosts. No dependency on a finished Argosy asset or a fixed crew size.

## Evidence to deliver

- A command to build, a command to run the scenarios and a nonzero exit for failed assertions. Pin the JetSelect revision used, compiler, options and fixed step.
- A summary per run with seed, run time, minimum swept gap and involved IDs, arrival count and time, saturation ticks, blocked time, peak acceleration, slot changes, and first divergent tick on replay failure.
- Optional CSV or JSON traces giving tick, ID, group, phase, truth pose and velocity, chosen intent, achieved velocity, nearest conflict, authority limitation and current socket. Make it possible to isolate one agent without changing outcomes.
- Benchmark 30, 84 and 256 agents in both sparse and crowded cases on a named CPU. Report median, p95, p99, steady-state allocations and peak memory. Time coordination separately from prediction, JetSelect, physics, rendering and file I/O. A provisional target is ≤2 ms p95 for 84 agents on one modern desktop core at 20 Hz for coordination alone, with no steady-state heap allocations. Establish a baseline before making this a release gate.
