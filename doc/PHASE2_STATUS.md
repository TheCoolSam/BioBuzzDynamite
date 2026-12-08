# Phase 2 overhaul: status, controls and robot test plan (Dec 8 2026)

Branch `claude/project-thread-c5uecz` (PR 3). Nothing here has been run on Ragnar yet. Keep `main` and
`competition-dec6-as-run` as they are until the robot tests below pass.

## What "verified" means here

| Level | Meaning |
|---|---|
| Compiled | Builds against the real FTC SDK 12.0.0 and Pedro 3.0.2 jars (FTC Dashboard stubbed). |
| Unit-tested | Pure logic checked by the `test/*Scenarios` programs. |
| Simulated | Checked against a simple simulated mechanism (ball path, flywheel, CR turret). Not physics-accurate. |
| Robot-verified | Run on Ragnar. **Nothing is at this level yet.** |

25 scenario suites, 3,719 checks, all pass (Dec 8).

| Part | Files | Level |
|---|---|---|
| Audit fixes (e-stop release, fault recovery, preload aim, alliance warning, config names) | `setup/MatchTurret`, `BioBuzzSimpleAuto`, docs | Compiled, unit-tested |
| CR turret feedback: Axon multi-turn, AndyMark analog/quadrature, cross-check | `turret/feedback/*` | Unit-tested, simulated |
| CR turret controller (profile, limits, stopping distance, stall, e-stop) | `turret/CrTurretController` | Unit-tested, simulated |
| Turret setup file and backend choice | `turret/TurretSetup` | Unit-tested |
| HIVE targeting (upside-down camera, tilt voting, memory, no blind sweeps) | `vision/hive/*` | Unit-tested |
| Shared scoring state machine, shot log | `scoring/ScoringSequencer`, `ShotLog` | Unit-tested, simulated |
| Moving-shot lead | `scoring/MovingShot` | Unit-tested (maths only) |
| One-driver TeleOp | `BioBuzzMatchTeleOp`, `setup/TurretSystem`, `setup/MechanismProfiles` | Compiled only |
| Autos on the shared sequencer | `BioBuzzSimpleAuto`, `auto/SimpleAutoRunner` | Runner unit-tested and simulated with the sequencer; OpMode compiled only |
| Setup 4b CR turret, Setup 6 vision, Setup 7 mechanisms | `setup/CrTurretSetupOpMode`, `VisionCalibrationOpMode`, `MechanismTestOpMode` | Measuring logic unit-tested; OpModes compiled only |

## Controls (BIOBUZZ Match)

**Driver 1 can play the whole match alone.**

| Input | Action |
|---|---|
| Left stick / right stick | Drive (robot-centric) / turn |
| L1 | Slow |
| R2 (hold), Cross (latch) | Intake |
| L2 | Everything backwards |
| **R1 (hold)** | **Shoot**: the flywheel spins, the turret aims, and each ball is fed only when every check passes. While R1 is held **and the right stick is centred**, the robot may turn to keep the HIVE in the turret's reach. Touching the right stick always wins. |
| **Square (hold)** | **Manual shot** (vision down): fires at speed without needing a target. |
| Triangle / Circle | Keep the flywheel spinning on/off / flywheel off |
| D-pad up / down / right | Turret auto-aim on/off / straight-line hold / ball type (no colour sensor only) |
| Create + D-pad left | Confirm the turret centre again (CR turret) |
| INIT: Square / Circle / Triangle | BLUE / RED / turret is on its centre mark |

**Driver 2 is optional.** Triangle switches the turret to MANUAL (left stick, D-pad nudges, hold Cross to centre,
right stick trims the hood, R1 manual shot). Share is the turret emergency stop. Otherwise driver 2 calls each shot
(Cross made, Circle missed, D-pad long/short/left/right); the calls feed the trims and a CSV shot log saved on the
Control Hub when the OpMode stops (`biobuzz_shotlog_<time>.csv`).

## What blocks a shot (by design)

- Automatic shots need: flywheel at speed and steady, compression **calibrated** and settled, hood settled
  (estimated from its travel time), a known HIVE orientation, a calibrated aim point, the turret on target, and the
  robot slow enough for the moving-shot maths (until the ball speed is measured, that means nearly stopped).
- The manual shot needs only the flywheel at speed.
- In auto, a shot that is not ready in time is **skipped**, never forced. Leave + Park does not need the shooter or
  the Limelight.

## Hardware this depends on

- **Turret, 250 deg**: Axon MAX in **continuous** mode, configured as a Continuous Rotation Servo `pinion`, with
  either its 4th wire on analog `turretFeedback` (centre mark confirmed every INIT) or the AndyMark am-5200 on analog
  `turretEncoder` and/or a motor port `turretQuad`. Until Setup 4b is run, the code behaves exactly like today's
  positional servo (about +-70 deg, chassis turns to aim).
- **Feeder**: a DC motor named `feeder` (optional). Without it the transfer feeds, as at the Dec 5 event.
- **Limelight 3A** upside down on the turret, pipeline 0 seeing tags 30 to 45.
- Pinpoint odometry tuned (BIOBUZZ Tuning) for moving shots and the turret's memory of where the HIVE is.

## Robot test plan (in order, robot on blocks first)

1. **Setup 7**: each mechanism moves balls towards the flywheel; set powers; measure stall currents; ball-path and
   feeder release times. Save.
2. **Setup 4b** (only once the Axon is in CR mode): backend, band, neutral, direction, zero, ratio (expect about 2.5
   for 80T on 200T), limits, verify. Repeat VERIFY 3 times; write down the spread at 0 (target under 1 deg). Test
   Create (e-stop) during a move. Unplug the feedback wire during a slow move: the turret must stop.
3. **Setup 6**: geometry with a tape, orientation on both sides, tilt in both HIVE states for one side of each
   alliance, aim points. Check "Shootable now" says YES only with the HIVE state known.
4. **Setup 5 / Setup 3**: compression calibration and shot map as before (automatic shots are blocked without
   compression calibration).
5. **TeleOp on blocks**: R1 with no target must not feed; Square must feed at speed; driver 2 manual turret and
   e-stop; the right stick must override the chassis assist instantly.
6. **TeleOp on the field**: 20 stationary shots from 3 distances with driver 2 calling them; read the CSV. Then
   slow moving shots only after measuring the ball speed (`ballSpeedInPerSec` in the match settings).
7. **Autos**: Leave + Park with the Limelight unplugged; Preload + Park 5 times per alliance. Count skipped shots.

## Known gaps (not done yet)

- Setup 5 servo-position feedback for compression is not added (compression readiness is still a timed estimate).
- The auto still uses its own Dashboard powers and directions for intake, transfer and feeder, not the Setup 7
  profiles, and has no jam monitor.
- Auto in OPEN_LOOP flywheel mode still uses the old timed shot sequence (velocity mode uses the shared sequencer).
- Chassis-assist turn power (`1/360` power per deg/s, max 0.3), CR braking deceleration and max speed are
  conservative placeholders until measured.
- HIVE tilt-vote thresholds and memory times are first guesses from the game manual geometry, not field-tested.
