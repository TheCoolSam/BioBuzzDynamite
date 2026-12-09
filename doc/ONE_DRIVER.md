# One driver (gamepad 1) and Setup 8 driving

Written Dec 9, 2026. Desktop tests: `test/OneDriverScenarios.java`. **Not tested on the robot.**

## BIOBUZZ Match: everything on gamepad 1 (PS5)

Nothing on gamepad 1 or 2 was moved. The only addition is the ball count on Options + D-pad.

| Control | What it does |
|---|---|
| Left stick | Drive (robot-centric) |
| Right stick | Turn |
| L1 (hold) | Precision (slow) driving |
| R2 (hold) | Intake |
| Cross | Intake stays on (toggle) |
| L2 (hold) | Everything backwards (eject) |
| **R1 (hold)** | **SHOOT**: flywheel spins, turret aims, each ball fed when ready |
| Square (hold) | Manual shot (no target needed; use if vision is down) |
| Triangle | Pre-spin flywheel on/off |
| Circle | Cancel feeding + flywheel off |
| R3 (hold) | Chassis assist: robot may turn to keep the HIVE in the turret's reach |
| D-pad up | Turret auto aim on/off (off = turret holds centre) |
| D-pad down | Straight-line hold on/off |
| D-pad right | Ball type (only without the colour sensor) |
| **Options (hold) + D-pad up / down** | **NEW: "one more / one fewer ball in the robot"** (rumbles once) |
| Create + Circle | EMERGENCY STOP turret + ball path + flywheel (again to release; also clears a turret stall) |
| Create + D-pad left | Re-confirm the turret centre (turret on its mark, not moving) |
| INIT: Square / Circle | Alliance BLUE / RED |
| INIT: Triangle | Turret is on its centre mark |
| Pit: Create + Square | Forget the shot corrections |
| Pit: Create + D-pad up / down | Lead +/- 0.1 |

Hold Options first, then press the D-pad (while Options is held, D-pad up/down do not toggle auto aim or the
straight-line hold).

Only driver 2 has: manual turret steering, shot calls (made / missed / long / short / left / right) for the trims.
One driver does not need them: D-pad up (auto aim off) + Square still shoots straight ahead, and the trims just stay
as they are.

## Setup 8: Shooter AutoTune now drives

- Left stick drives, right stick X turns, robot-centric. Capped at 35 % power; hold LT for 15 %.
- Driving pauses while a ball is fired and until the shot is called (A / D-pad / X / B), so trials stay clean.
- RT fires only after the sticks have been centred 0.5 s and the robot is still (under 2 in/s).
- **Create + Triangle: STOP everything** (drive, flywheel, ball path, turret); again to release. Driver Station STOP
  always works too.
- The distance comes from the Limelight, so nothing is measured by hand. Drive to a corner, the other corner, close
  in, and shoot at each.
- Match code is unchanged by this.
