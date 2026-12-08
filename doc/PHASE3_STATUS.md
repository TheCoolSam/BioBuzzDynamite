# Ragnar Phase 3: status tracker

Spec: [RAGNAR_PHASE3.md](RAGNAR_PHASE3.md). Branch: `claude/project-thread-9xt3cw`, built on the Phase 2 branch
`claude/project-thread-c5uecz` (e5f88a1). `main` and `competition-dec6-as-run` are untouched.

**Nothing in this file has run on Ragnar.** Levels used below:

| Level | Meaning |
|---|---|
| Compiled | Builds against the real FTC SDK 12.0.0 + Pedro 3.0.2 jars (FTC Dashboard stubbed in the cloud build). |
| Unit | Pure logic checked by a `test/*Scenarios` program. |
| Integration | The production OpMode path (TurretSystem / ScoringSequencer / auto runner) exercised in a scenario. |
| Sim | Checked against a simple simulated mechanism. Not physics-accurate, not field proof. |
| Bench / Field | Run on the robot. **Nothing is at this level.** |

Status: IN PROGRESS (session 1 started Dec 8 2026). Updated at every commit.

## Requirements

Legend: DONE = implemented + tests at the level shown; PARTIAL = implemented, a named piece is missing; OPEN = not
started. "Measure" lists what only the robot can provide (nothing below was measured).

### P0 Competition reliability

| ID | Status | Level | What landed | Measure on the robot |
|---|---|---|---|---|
| R01 Feedback + turret safety | DONE | Unit, Sim, Compiled | Measurement uncertainty; AndyMark analog rejects out-of-band volts BEFORE wrap; independent quadrature sign (Setup 4b measures each signal); hand centre confirm refused for absolute backends / while powered / while moving; latched frozen-feedback detector; encoder-only quadrature port never powered or reset; controller bounds FINAL power after neutral+kS, measured-coast stopping protection with uncertainty, stall latch, faults never "on target"; turret setup rev 2 with operational +-120 separate from measured physical limits, malformed values rejected; Setup 4b enforces limits (hard cap +-135 before limits are measured). | Which feedback is installed (Axon 4th wire vs am-5200, model, wiring, ratio); +-128 safe physical clearance, cable drag/twist; braking decel; neutral/kS each way; repeatability. |
| R02 Driver controls | DONE | Unit, Compiled | `DriverControls`: robot-centric, deadband/expo, precision, optional slew + battery comp, saved prefs (`biobuzz_driver_prefs.txt`). Chassis assist ONLY while R3 is held (configurable, can be NONE); R1 alone never turns the chassis; right stick cancels at once; fades with translation; bounded + slewed. `DriverFeedback`: rate-limited rumble (ready, release evidence, near limit, reacquired, vision lost, jam/fault; no "scored" cue) and a "how to recover" hint for every blocker. | Assist power per deg/s (placeholder 1/360), driver feel. |
| R03 Ball path + sequencer | DONE | Unit, Sim, Compiled | Explicit INTEGRATED_TRANSFER / DEDICATED_FEEDER (Setup 7 picks; missing feeder = BALL PATH FAULT, never a silent switch); 13-state ball model; possession needs evidence (stage sensor or KNOWN count; `BallInventory`); unclear colour never silently pollen for automatic shots; graded evidence (feed commanded / stage cleared / rpm dip / release probable / exit confirmed), timeout alone not counted; one-ball feeding (transfer still during a dedicated feed, release stops `feedAfterClearSec` after the stage clears); e-stop overrides back-off/eject/jam; cancel; time+setpoint-aware frozen encoder; stall dip classified; compression must match the latched ball; hood must be calibrated for automatic shots; separate compression LOAD position. | Stage-to-release time and feed-after-clear (Setup 7); pre-spin isolation back-off validity; jam currents; whether the goBILDA wheels removed the dead spot under motor power. |
| R04 Auto + fault domains | DONE | Unit, Compiled | `FaultDomains` (DRIVE / LOCALIZATION / TURRET / VISION / FLYWHEEL / BALL_PATH / HOOD_COMP, latched faults, explicit recovery) reported in Match; autos: KNOWN preload count + type set in INIT (R1/R2), Setup 7 names/powers/directions + jam monitors + colour sensor, shared sequencer in EVERY flywheel mode (timed readiness only if `TIMED_FALLBACK_CHARACTERIZED`), wall-clock deadlines, settle needs position + heading + velocity, INIT text fixed (no "4 pollen touching it"). | 20 Leave+Park runs, 20 Preload+Park per alliance. |

### P1 Intelligent targeting

| ID | Status | Level | What landed | Measure on the robot |
|---|---|---|---|---|
| R05 HIVE world model | DONE | Unit, Compiled | `HiveWorldModel`: 2D Kalman HIVE position with covariance, Mahalanobis outlier gate, restart after 8 consistent rejects, drift growth while unseen, optional field prior (only from a validated start pose), bearing + bearing sigma from the turret pivot, localization reset transforms (or forgets on unknown old pose). Replaces the old running average in `HiveTargeting`; gives `predictedTurretDeg` for pre-aim/search/unwind, never a shot permit. Turret requests now use the Pinpoint-frame heading (`MatchOdometry.poseHeadingDeg`) so x/y/heading are one frame (the driver "forward" offset used to mix frames); Pinpoint re-zero is reported to `TurretSystem.localizationReset`. | Bearing sigma vs range; drift rate; whether the field prior is worth enabling. |
| R06 Tag / tip logic | DONE | Unit, Compiled | Competition: UNKNOWN alliance targets nothing. Limelight frame id (`getTimestamp`) is the authoritative dedupe key. Frames with no pose history are dropped and counted (`uncompensatedFrames`), never "assume still". Tag ranges outside 6-200 in dropped. One contradicting frame (both clusters up, or tipping) inhibits shots at once and needs 2 agreeing frames to clear; contradictions also stop refreshing the old state. Partial cluster with no learned centre is never shootable. Mirror (BLUE from RED teaching) only after `mirrorValidated`; single-tag normals only after `singleTagNormalValidated` with a chosen `tagNormalAxis`; optional `extraLatencySec`. | Real tilts per state and alliance; single-tag normal axis; latency; conflict rate on a field. |
| R07 Blind sector + unwind | DONE | Unit, Sim, Compiled | `TurretUnwindPlanner` (TRACKING / PREDICTIVE_TRACKING / APPROACHING_LIMIT / LIMIT_HOLD / UNWIND_PREPARE / UNWINDING / REACQUIRING / MANUAL / FAULT): continuous bearing, physical command always inside the operational limits so moves go through zero (e.g. +120 to -110 = -230 deg), rear sector = hold latched endpoint + block shots + tell the driver, hysteresis + dwell + side latch (crossing +-180 alone never unwinds), predictive early unwind from yaw rate/accel over a bounded horizon with confidence gate, cancel on driver reversal, reacquire needs settle + fresh camera frame. Integrated in `TurretSystem` for CR and measured positional turrets; `TurretAimSolver` now only supplies the R3 chassis assist. | Real unwind speed (`unwindDegPerSec`, default 300 is a guess); cable behaviour through a full sweep. |
| R08 Turret feedforward | PARTIAL | Unit, Compiled | Bearing rate = -yaw + (py*vx - px*vy)/r^2 (yaw-only without localization) fed to the CR controller's moving-target profile from Match and auto (Pinpoint yaw rate + velocities); controller from R01 has kV/kA, asymmetric kS, anti-windup, braking, stall. Shown in Match telemetry `[plan, ff]`. Missing: adaptive gains and backlash model need Setup 4c system ID (R10). | Loaded step response both ways, tracking lag at 90-180 deg/s chassis yaw. |

### P2-P4

| ID | Status | Notes |
|---|---|---|
| R09 AutoTune + config store | OPEN | |
| R10 Turret AutoTune (4b/4c) | OPEN | |
| R11 Vision/mechanism calibration + pre-match | OPEN | Setup 6 must gain mirror / single-tag-normal / latency validation (R06 fields exist, all default OFF). |
| R12 Pedro/Pinpoint auto accuracy | OPEN | Some pieces landed in R04 (wall clock, settle, shared sequencer). |
| R13 Joint optimizer | OPEN | |
| R14 Shooter AutoTune | OPEN | |
| R15-R19 | OPEN | |
| R20 Tests + gates | ONGOING | Every stage adds scenario suites. |

## Controls (BIOBUZZ Match, Phase 3)

Driver 1: left stick drive / right stick turn (robot-centric), L1 precision, R2 intake (Cross latches), L2 reverse,
**R1 hold = automatic shoot (never turns the chassis)**, **R3 hold = chassis assist** (right stick cancels),
Square hold = manual shot, Triangle = pre-spin, Circle = cancel + flywheel off, D-pad up auto-aim, D-pad down
straight hold, D-pad right ball type (no colour sensor), **Create + Circle = EMERGENCY STOP** (turret + ball path +
flywheel), Create + D-pad left = confirm turret centre. Driver 2 (optional): Triangle manual turret, **Share =
EMERGENCY STOP** (same), Options + D-pad up/down = ball count, shot calls as before.

Auto INIT (gamepad 1): Square/Circle alliance, R1 preload count, R2 preload type, D-pad park offsets, Create = turret
centre confirm.

## Stage log

- Stage 0: spec saved, tracker created, branch created from e5f88a1. Baseline: 25 suites, all pass.
- Stage 1 (R01): turret feedback/controller safety. 26 suites pass (Phase3TurretScenarios added).
- Stage 2 (R02-R04): controls, ball path, sequencer, fault domains, autos. 27 suites / 3,826 checks pass.
  Phase 2 tests changed on purpose: frozen-encoder test (steady quantized rpm at the setpoint is no longer a fault),
  setup soft-limit test (operational +-120 cap), "NO FEEDER" wording.
- Stage 3 (R05-R08): HIVE world model, tag/tip rules, unwind planner, feedforward, frame-consistent heading.
  29 suites pass (Phase3VisionScenarios, Phase3UnwindScenarios added). Phase 2 vision test changed on purpose: a frame
  without pose history is now dropped (was: assumed still); BLUE borrows RED teaching only once the mirror is validated.
