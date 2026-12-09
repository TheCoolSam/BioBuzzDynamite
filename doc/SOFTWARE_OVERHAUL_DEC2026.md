# BIOBUZZ software overhaul (Dec 2026)

Branch `dev/software-overhaul`, merged into `main`. The exact code run at the Dec 5-6 event is kept on
branch `competition-dec6-as-run` (commit 83b5465). Install that branch if anything here misbehaves.

## Verification status (read this first)

| Area | Compiled | Unit-tested (desktop, simulated) | Bench-tested | Robot-tested |
|---|---|---|---|---|
| Turret feedback calibration + health checks | yes | yes | **no** | **no** |
| Turret controller, soft limits, e-stop, manual | yes | yes | **no** | **no** |
| Aim solver, chassis assist / unwind | yes | yes | **no** | **no** |
| HIVE target selection, lock, tipped detection | yes | yes (synthetic tags) | **no** | **no** |
| Field model (aim when tags out of view) | yes | yes | **no** | **no** |
| Compression controller (pollen / nectar) | yes | yes | **no** | **no** |
| Shooter state machine, preload back-off | yes | yes | **no** | **no** |
| Jam monitor | yes | yes | **no** | **no** |
| BIOBUZZ Match TeleOp integration | yes | partly (logic classes only) | **no** | **no** |
| Autos: Leave + Park, Preload + Park | yes | yes (runner simulation) | **no** | **no** |
| Setup 4-7 calibration OpModes | yes | no | **no** | **no** |

Nothing in this overhaul has run on the robot yet. "Unit-tested" means simulated inputs on a laptop
(`tools/run-desktop-tests.ps1`, 120 new checks in `test/OverhaulScenarios.java`, all suites pass).
`./gradlew :TeamCode:assembleDebug` builds.

## Audit

- **Competition OpMode:** `BIOBUZZ Match` (`BioBuzzMatchTeleOp`) is the TeleOp. Both autos preselect it.
- **Duplicates found:** four TeleOps and two autos could all drive the robot. The old ones are now
  `@Disabled` with a note (BioBuzzTeleOp, BioBuzzStationaryTeleOp, BioBuzzAutonomous "Fixed Route",
  LimelightAutoAimOpMode, TurretHardwareBenchOpMode). `PartnerLeaveAuto` stays (file we give partners).
- **Two turret stacks:** `turret/*` (CR + MultiTurnServoFeedback, from the old design) and
  `setup/MatchTurret` (positional servo). The match code now uses only `MatchTurret`, which uses the new
  `PositionalTurret*` classes. The old stack is left for the disabled OpModes only.

## Bug list

1. **MultiTurnServoFeedback treats its first reading as zero.** In servo mode the analog signal is
   absolute, so a turret that powers up off-centre was "zero" at the wrong place. New
   `PositionalTurretFeedback` uses an absolute, calibrated table.
2. **Turret span was calibrated from Limelight tx** (about 361 deg measured), which mixes camera error and
   robot motion into the gear ratio. Replaced by a voltage sweep plus a measured reference angle (Setup 4).
3. **Shooter logic was scattered booleans:** flywheel on, at speed, compression and feed were checked in
   different places, so a ball could be fed while the plate was still moving. Now one
   `ShooterStateMachine` (OFF, SPINNING_UP, AT_SPEED, READY, FEEDING, RECOVERING, FAULT).
4. **Preload sequencing:** with a full ball path, the first ball sat against a wheel that was still
   spinning up and got pushed in slow. The state machine now backs the transfer off briefly when spin-up
   starts and never feeds before READY. This is a software mitigation only (see hardware dependencies).
5. **Auto shot anyway after a spin-up or recovery timeout.** Now the shot is skipped and reported
   ("not ready, shot skipped"), and the robot still parks. `fireWhenNotReady` restores the old behaviour.
   The spin-up limit went from 4.0 s to 4.6 s so a slower open-loop wheel is still seen as ready.
6. **Target group lock had no staleness check:** an old Limelight frame could keep steering. The new
   selector rejects frames older than 0.15 s and outputs no error while coasting.
7. **Any CELL tag could be chosen**, including the other alliance's. Now filtered by alliance (manual tag
   IDs 30-45).
8. **No jam handling:** a stuck ball stalled the transfer until a driver noticed. `JamMonitor` reverses
   briefly, retries twice, then stops and shows a fault.

## Axon MAX MK2 and the 2.5:1 gear (cannot work as specified)

- The Axon MAX MK2 in **servo mode** turns at most about **350 deg** (goBILDA listing) to 360 deg (Axon
  docs) on 500-2500 us. It has no multi-turn mode while in servo mode.
- Through **2.5:1**, that is about **140 deg of turret travel** (350 / 2.5), i.e. about +-70 deg.
- **+-125 deg (250 deg total) would need 625 deg at the servo.** Servo mode cannot do that. This was not
  changed or worked around silently; the code limits the turret to what calibration measures.
- The 4th wire is analog position feedback. Axon publishes no voltage spec yet ("docs coming soon"), so
  the code makes no assumption: Setup 4 measures the voltage curve and refuses a curve that reverses or
  wraps inside the travel.
- Ways to really get +-125 deg (team decision, none done):
  1. Gear about 1.4:1 or less (350 / 250), losing resolution and torque at the turret.
  2. CR mode plus an external absolute encoder on the turret (e.g. a REV Through Bore in absolute mode).
  3. A multi-turn servo or a small motor with an encoder.
- Until then: soft limits default to the calibrated range minus 3 deg, and the chassis-assist turns the
  robot for targets outside it (only with good odometry and only when the driver is not turning).

## What changed (by area)

- **Turret:** `TurretFeedbackCalibration` (revisioned table, save/load), `PositionalTurretFeedback`
  (health: disconnected, out of range, jump, stale, not following, uncalibrated; needs 5 good readings to
  recover), `PositionalTurretController` (hold centre, manual, auto angle, auto camera; soft limits; e-stop),
  `TurretAimSolver` (reachable angle, chassis assist with hysteresis). Without a valid verified calibration
  the turret is **held straight**, exactly like at the event.
- **Vision:** `vision/hive/*`: tag map from the manual, selector with acquire / lock / coast / reacquire,
  vote-based "which CELL is up" (needs a measured camera pitch; never guesses), field model that remembers
  where each CELL was seen so the turret can point at it while it is out of view.
- **Compression:** `CompressionController` with separate pollen and nectar settings chosen from the ball
  colour, safe range, and a settle-time estimate. Telemetry says **ESTIMATED**: there is no sensor on the
  plate. Without a calibration file it falls back to the bench values (flagged unverified).
- **Intake / transfer:** separate powers and an optional stall-current jam threshold (Setup 7). Motors
  are driven by power, so a motor swap (e.g. 1150 rpm intake, 435 rpm transfer) needs only a re-tune.
- **Autos:** `BIOBUZZ Auto: Leave + Park` and `BIOBUZZ Auto: Preload + Park`. The preload shot only feeds
  when flywheel at speed, compression ready, and our CELL is locked within 4 deg of the camera centre (always,
  with or without turret feedback). With the turret held straight, the robot turns in place at the shot spot (at
  most 15 deg, inside the heading-hold fault limit) to bring the CELL to the centre. Otherwise it skips and parks.
- **Alliance in auto INIT:** until Square or Circle is pressed in that INIT, the screen shows "ALLIANCE NOT
  PICKED" and gamepad 1 rumbles; the auto then runs with the last saved alliance.

## TeleOp controls that changed (BIOBUZZ Match)

Unchanged: R1 flywheel on, Circle flywheel off, Square transfer override, driving.

New, only once Setup 4 has saved a verified turret calibration:
- Driver 1 D-pad up: turret tracking on / off.
- Driver 2 Triangle: manual turret on / off (stick), hold Cross: back to centre.
- Driver 2 Share: turret emergency stop (press again to release).

Without the calibration, telemetry shows `Turret HELD STRAIGHT` and these do nothing.

## Physical testing checklist (in order)

1. **Config:** in the Robot Controller config add an **Analog Input named `turretFeedback`** on the port
   the Axon 4th wire goes to. Keep everything else as is.
2. **Wire check:** Setup 4, LIVE page: voltage must change smoothly when you jog. 0 V or 3.3 V stuck =
   wiring problem.
3. **Setup 4: Turret Feedback Calibration.** Range (Square / Circle at the safe ends), Sweep (Cross),
   Zero (Triangle with the turret straight), Scale (set a known angle with a protractor, Cross), Verify
   (Cross, spread should be under 2 deg), Triangle saves verified. Write down the implied gear ratio it
   shows; a big difference from 2.5 means slipping or a wrong reference.
4. **Setup 5: Compression Calibration.** Safe ends, pollen and nectar settings, measure both gaps with
   calipers, tune the settle time until the rumble matches the plate stopping (slow-motion video), save.
5. **Setup 6: Vision Calibration** on the field: alliance, sign check (2 x Cross), yaw offset (Triangle),
   pitch and lens position measured by hand, save. Watch "Lock stability": few state changes, small spread.
6. **Setup 7: Intake + Transfer Test.** Tune each power, do 5 ball-path runs with pollen and 5 with nectar
   (times should be close), set the jam threshold with a blocked ball, save.
7. **BIOBUZZ Match, robot on blocks:** flywheel on with a full ball path. The first ball must not be fed
   before "READY". Fire 4 balls; each shot should show `shot seen`. Then a jam on purpose: transfer must
   reverse, retry twice, then show the fault.
8. **Turret on the field:** tracking on, drive around. Check: it never hits a hard stop, it stops at the
   soft limit, chassis assist turns the robot only when you are not turning, e-stop works.
9. **Autos:** Leave + Park 5 times from each start. Then Preload + Park with the flywheel unplugged:
   it must print "shot skipped" and still park.

## Remaining hardware dependencies

- The Axon 4th-wire signal wire to an analog port (not wired at the event).
- The 2.5:1 gear limits the turret to about +-70 deg (see above).
- Camera pitch and lens position must be measured by hand.
- The feeder being designed in CAD: the dead zone between the ramp and the shooter is mechanical. The
  code cannot push a ball it cannot reach. Once it exists, tune it with Setup 7.
- Preload with a full ball path: the back-off helps, but if the ball path presses the first ball into the
  wheel mechanically, only a gate or feeder fixes it.
- No sensor on the compression plate: readiness is a time estimate.
- Drive motors have no encoders; distance in auto comes from the Pinpoint only.

## Update Dec 8: CR pinion + AndyMark encoder (the +-125 deg turret)

> **Dec 9 merge note (worlds-code on main).** The Phase 2/3 and worlds-code stack replaced the TeleOp turret with
> `TurretSystem` (Setup 4 / 4b / 4c / 4d, saved in `biobuzz_turret_setup.txt`), which already has an "Axon CR +
> AndyMark am-5200" backend and the Axon + HexBore pairing for an encoder geared faster than 1:1. BIOBUZZ Match and
> the autos use that, not the Dec 8 path below. The Dec 8 classes stay (they compile, their tests run, and the old
> MatchTurret tuning page uses them), and its OpMode is renamed so there is only one Setup 8 (Shooter AutoTune).
> The Dec 8 e-stop fixes are kept in MatchTurret; TurretSystem had its own.


+-125 deg is a requirement, so the turret moves to the CR route (option 2 above):

- **Pinion servo reflashed to CR mode** (goBILDA `Axon_MAX_MK2_CR_Mode.sfm`, Axon Software MK2 v2.0.0, "Success
  Update!", joystick test spins continuously). To go back: flash `Axon_MAX_MK2_Servo_Mode.sfm`.
- **Angle from an AndyMark HexBore absolute encoder (am-5200) on the turret**, ABSOLUTE ANALOG output (about 0..1 V
  per encoder turn). The whole turret travel must fit inside one encoder turn, away from its 0/1 V jump:
  encoder at most ~1.4 turns per turret turn (1:1 is ideal), and **turret straight = about 0.5 V** (re-clock the
  encoder on its shaft before meshing if not). The code refuses a travel that crosses the jump; it never counts turns.
- New code: `turret/EncoderTurretCalibration` (saved in `biobuzz_turret_encoder.txt`), `turret/CrTurretDrive`
  (closed loop: P + damping + friction power, slow zone near the soft limits, never pushes past them, latched stop if
  it turns the wrong way), `turret/TurretAngleMap` (both sensors share the same health checks), and
  **"Dec 8 CR Turret Cal (not used by Match)"** (was "Setup 8: CR Turret Calibration").
- `MatchTurret`: with a CR servo the turret is only powered from a trusted, verified encoder angle. Otherwise the
  power is 0 (the old dead-reckoned CR path no longer powers it). TeleOp telemetry says "STOPPED" instead of "HELD
  STRAIGHT".
- **Fixed:** releasing the turret e-stop (driver 2 Share) now re-enables the turret, and the e-stop zeroes CR power
  (before, the controller stayed stopped all match, and a CR servo would have kept its last power).

### Config changes for the CR turret
1. `pinion`: change its type to **Continuous Rotation Servo** (same port).
2. Add an **Analog Input named `turretEncoder`** on the port the AndyMark FTC cable is plugged into. Each REV
   analog connector carries two channels; if that OpMode's LIVE page stays near 0 V while the turret turns, change the
   channel number.
3. `turretFeedback` (Axon 4th wire) is not used in CR mode.

### Dec 8 CR Turret Cal in short (robot on blocks, pinion meshed)
LIVE (smooth volts) -> ZERO (turret straight, Triangle; aim for ~0.5 V) -> DIRECTION (hold Cross) -> SCALE (known
angle LEFT with a protractor, Cross) -> RANGE (jog slowly into each end, Square / Circle; it says whether +-125 is
met) -> TUNE (hold Cross for 0/+30 steps) -> VERIFY (hold Cross; Triangle saves verified). Nothing moves unless a
button is held.

Status: compiled and unit-tested (simulated). **Not run on the robot.** CR turret tuning values (kP, friction,
max power) are starting guesses until page 6 of that OpMode.

## Files

New: `turret/TurretFeedbackCalibration.java`, `turret/PositionalTurretFeedback.java`,
`turret/PositionalTurretController.java`, `turret/TurretAimSolver.java`, `vision/hive/HiveTagMap.java`,
`vision/hive/TagObservation.java`, `vision/hive/HiveTargetSelector.java`, `vision/hive/HiveFieldModel.java`,
`scoring/CompressionController.java`, `scoring/ShooterStateMachine.java`, `robot/JamMonitor.java`,
`setup/TurretFeedbackCalibrationOpMode.java`, `setup/CompressionCalibrationOpMode.java`,
`setup/VisionCalibrationOpMode.java`, `setup/MechanismTestOpMode.java`, `test/OverhaulScenarios.java`,
this document.

New (Dec 8): `turret/EncoderTurretCalibration.java`, `turret/CrTurretDrive.java`, `turret/TurretAngleMap.java`,
`setup/CrTurretCalibrationOpMode.java`.

Modified: `turret/PositionalTurretFeedback.java`, `turret/TurretFeedbackCalibration.java`, `BioBuzzMatchTeleOp.java`, `BioBuzzSimpleAuto.java`, `auto/SimpleAutoRunner.java`,
`setup/MatchTurret.java`, `setup/MatchSettings.java`, `setup/MatchOdometry.java`,
`setup/MatchTuningOpMode.java`, `test/SimpleAutoScenarios.java`, `tools/run-desktop-tests.ps1`.

Disabled (kept, not deleted): `BioBuzzTeleOp.java`, `BioBuzzStationaryTeleOp.java`,
`BioBuzzAutonomous.java`, `test/LimelightAutoAimOpMode.java`, `test/TurretHardwareBenchOpMode.java`.
