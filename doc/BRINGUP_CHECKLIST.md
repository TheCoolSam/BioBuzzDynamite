# Competition day: what actually runs (Dec 5)

Use **`BIOBUZZ Simple Auto`** and **`BIOBUZZ Match`** (TeleOp). They need no Pedro tuning, turret encoder or feeder.
`BIOBUZZ TeleOp` and `BIOBUZZ Fixed Route` will NOT start until everything further down this page is done.

Robot configuration: motors `frontLeft` `frontRight` `backLeft` `backRight` `flywheel` `transfer` `intake`;
servos `hood` `compression` `pinion`; I2C `colorSensor` (REV Color Sensor V3), `pinpoint` (goBILDA Pinpoint);
`limelight` (Limelight 3A, USB). Only `flywheel` needs an encoder cable.

## One hour, in this order

Everything is in **`BIOBUZZ Tuning`** (gamepad 1, L1/R1 change page) unless it says otherwise. All of it saves on the robot.

| Minutes | Do |
|---|---|
| 0-5 | Swap the two Pinpoint plugs (forward pod in **X**). Install the code. |
| 5-10 | Page 1, robot on blocks: hold Cross, flip any motor that runs backwards with Square. **Driving works now.** |
| 10-15 | Page 3: nectar, pollen, hood. Square saves. |
| 15-18 | Page 4: Cross, automatic PIDF. |
| 18-22 | Page 5: turret on its mark, HIVE tag 5 ft in front. Cross, then Square. |
| 22-30 | Page 6: pollen shots from 3 distances. Square saves each. |
| 30-33 | `Setup 2: Color Sensor Teach`. |
| 33-50 | Pedro, http://192.168.43.1:10158 : **Pinpoint Tuner**, **Foresight Tuner**, then Tests, Line. No pasting, no rebuild. |
| 50-60 | `BIOBUZZ Simple Auto` on the floor. |

Short on time: skip Pedro. The auto then drives on the Pinpoint by itself.
Page 2 is only needed if Pinpoint Tuner was not run. Turret on its centre mark before every INIT.

---

# Bring-up checklist: built robot to shooting on the move in about 90 minutes

Do the steps **in order**: each one needs the one before it. Times are for a team that has read this once.
Charged battery for every step. Laptop on the robot Wi-Fi for steps 3, 4 and 5 (Dashboard / Pedro page).

## 0. Robot configuration on the Driver Hub (10 min, once)

| Name | Type | Where |
|---|---|---|
| `frontLeft` `backLeft` `frontRight` `backRight` | goBILDA 5203 motor | drive |
| `pinpoint` | goBILDA Pinpoint Odometry Computer (I2C) | odometry |
| `flywheel`, `flywheel2` | motor (encoder on `flywheel`) | shooter |
| `intake`, `transfer` | motor | ball path |
| `feeder` | Continuous Rotation Servo (optional: only the autos use it, once it is built) | feeder wheel |
| `hood`, `compression` | Servo | Axon hood and compression |
| `pinion` | Servo, or Continuous Rotation Servo if it was programmed to CR mode | turret pinion |
| `turretFeedback` | **Analog Input**: the turret Axon's 4th (feedback) wire | turret angle (the match code looks for exactly this name) |
| `limelight` | Limelight 3A | turret camera |
| `colorSensor` | **REV Color Sensor V3** (I2C) | behind the ramp wall |

No pitch/gap feedback wires, no beam breaks, no HuskyLens, no separate turret encoder: the code
no longer needs them. The turret angle comes from the turret Axon's own feedback wire, counted through the
2.5:1 pinion (80T on 200T; `TurretHardwareConfig.BACKEND = ANALOG_SERVO_FEEDBACK`).

**Centre the turret before every INIT** anyway (mark the turntable and the frame so it lines up by eye): without
a verified feedback calibration the turret is held straight from where it starts. Once Setup 4 (Turret Feedback
Calibration) has saved a verified calibration, zero comes from that calibration, not from where the turret sits at
INIT. If the feedback goes bad mid-match (wire pulled, jump, not following), the turret returns to its calibrated
centre and tracking pauses until the reading is healthy again.

## 1. `Setup 1: Robot Self-Check` (5 min)

- **A**: every name above, Pinpoint, Limelight, colour sensor, battery. Fix every FAIL before going on.
- **X** (robot on blocks): each wheel, intake, transfer, flywheel(s), feeder spins. Each line says what it
  should do. A wheel that turns backwards is fixed by the Pedro Mecanum Tuner in step 2, not by hand.
- **Y** (floor): forward, strafe and turn pushes. It prints how far the robot drifted sideways and how much it
  turned. Run it again after step 2 to see the improvement.

## 2. Pedro AutoTune (25-30 min): path-following autos

Follow [PEDRO_AUTOTUNE_GUIDE.md](PEDRO_AUTOTUNE_GUIDE.md): Mecanum Tuner (wheel directions), Pinpoint Tuner,
Foresight Tuner. Paste the results, set `PedroConstants.HARDWARE_AND_TUNING_CONFIRMED = true`, rebuild.

This tunes path-following autos. It does NOT make TeleOp drive straighter: TeleOp sends stick power straight to the
wheels. `BIOBUZZ Match` drives straight by holding its Pinpoint heading instead.

## 3. Turret and Limelight (10-15 min)

1. `Turret Hardware Bench`, in `TurretHardwareConfig` (the backend is already set to the servo feedback):
   - SENSOR_ONLY, turret centred at INIT: turn the turret slowly by hand through 144 deg (one servo turn).
     Read the lowest and highest `Raw` volts: set `ANALOG_ZERO_TURN_VOLTS` / `ANALOG_FULL_TURN_VOLTS` to them
     and `ANALOG_VALID_MIN/MAX_VOLTS` just inside them. Set `WIRING_AND_TRANSFER_CONFIRMED = true`.
   - Turn the turret LEFT by hand: `Actual angle` must go up. If it goes down set `ENCODER_SIGN = -1`.
     Check 90 deg by hand reads about 90 deg; then set `OUTPUT_SIDE_ONE_TO_ONE_CONFIRMED` and `ENCODER_SIGN_VERIFIED`.
   - CR_DEADBAND, SIGN_TEST, SMALL_STEPS, SWEEP as the bench screen says (it prints the CR calibration to paste),
     then the remaining `*_CONFIRMED` flags. The TeleOp will not move the turret until they are set.
2. `Limelight Auto Aim` (Bench): tag IDs, upside-down camera setting, and check the turret centres on a tag
   ([TUNING_QUICKSTART.md](TUNING_QUICKSTART.md) section 2).

## 4. `Shooter & Hood Bench Tuner` (10 min)

1. `AUTO_TUNE_PIDF` with the flywheel stopped; wait for Done.
2. **Y** switches pollen/nectar. For each ball set `POLLEN_RPM`/`NECTAR_RPM` and the compression
   (D-pad left/right) so a hand-fed ball leaves cleanly without shaving. Shoot a few with the recovery boost on.
3. `SAVE_CALIBRATION`.

## 5. `Setup 2: Color Sensor Teach` (3 min)

Ball path empty: **X**. Then for pollen, red nectar and blue nectar (D-pad picks): hold the ball at the sensor
hole, **A** 3-5 times turning it a little. **Y** saves and then shows "Reads as" live: test every ball.

## 6. `Setup 3: Shot Map Wizard` (25 min)

1. First run asks for the hood and compression **stops** (2 min): jog each onto its stops, **A** at each.
2. Turret straight, robot aimed at the HIVE by hand. Tape-measure from the turret centre to the HIVE.
3. For pollen, then nectar, at 3-4 distances (for example 36, 60, 84, 108 in): **LB** load, **RT** fire,
   then **D-pad up** (went over/high), **D-pad down** (short/low) or **A** (scored). The hood moves itself
   (it bisects between a high and a low shot, usually 3-6 shots per distance). **A** saves that distance.
   Aim for the part of the HIVE where the ball stays in; call anything else high or low.
4. The files are written after every saved distance. The next TeleOp INIT uses them
   ("Launcher setup ... shots: Shot Map Wizard" on the Driver Station).

## 7. `BIOBUZZ TeleOp` check (10 min)

- Driver Station must show `Ball sensor` reading balls and `Launcher setup: hood stops measured | shots: Shot Map Wizard`.
- Stationary shots from 3 distances, both balls. Small misses: driver-2 shot trims (they are saved).
- Moving shots: start slow (half speed, past the HIVE). If moving shots land consistently ahead or behind,
  the flight-time estimate is off: re-run step 6 at that distance or use the trims.

## What is still an estimate (measure if shots show it)

- Muzzle position and launch angle (`LauncherSetup`, from CAD): shifts moving-shot lead by about an inch.
- Flight time: from wheel speed, about +-25 %. It only matters while moving.
- Ball travel time from colour sensor to feeder (`stageDelaySec` = 0.3 s in `RobotHardwareConfig`).
- Camera/turret transform and HIVE cell geometry in `RobotHardwareConfig` are still the old placeholders;
  measure them before trusting the TeleOp's aim at long range.
