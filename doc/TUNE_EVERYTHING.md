# Tune: Everything (patch 0007)

> **Dec 2026 update:** pollen only, no shooting while moving. Flight times and moving shots were removed. Step 2 is now **wheel directions** (one wheel at a time, Cross = forward, Circle = backward, Square = a different wheel moved), so there are 9 steps. Each step now shows WHY / YOU NEED / HOW / DONE WHEN. The step-by-step tutorial is [START_HERE.md](START_HERE.md).

One OpMode, **Tune: Everything (2 h)**, runs every tuning step in order. It skips steps that are already saved and OK, keeps its progress in `biobuzz_tune_progress.txt` across restarts, and moves on by itself when a step saves.

Match code is unchanged unless you turn moving shots on at the end of the moving step (hold Triangle 1 s).

## PS5 controller

| Do this | Means |
|---|---|
| Click the touchpad (press it down) | Start the step / ball MADE |
| Swipe up / down | Ball went LONG / SHORT |
| Swipe left / right | Ball went LEFT / RIGHT |
| Short swipe / long swipe | A little / a lot |
| Two fingers held 1 s | Finish or skip this step |

A resting finger never counts. Slow drags and diagonal swipes are ignored, and the screen says why. The old button calls still work.

Lightbar: amber = not ready, green = ready to shoot, blue + rumble = waiting for your call, white flash = call recorded, purple + 2 blips = step done, red = stopped.

## Steps (about 120 min)

| # | Step | Min | What happens |
|---|---|---|---|
| 1 | Touchpad check | 1 | Swipe up, swipe right, click. Learns which way the pad reads. |
| 2 | Flywheel PIDF | 5 | The existing self-tuning PIDF (BIOBUZZ Tuning page 4). |
| 3 | Turret limits | 10 | Hold R2 (left) or L2 (right). The turret creeps at 12 deg/s until it stalls, saves the end 1.5 deg inside, then backs off. Stops at 130 deg if there is no stop. Let go to stop at once. |
| 4 | Turret system ID (4c) | 10 | Unchanged. |
| 5 | Feed test | 10 | Mechanism test. |
| 6 | Ball counter (7b) | 8 | Unchanged. |
| 7 | Camera (Setup 6) | 15 | Unchanged. |
| 8 | Shots (Setup 8) | 35 | Shooter AutoTune, now with touchpad calls. |
| 9 | Flight times | 1 | Filled from physics, every 6 in. No slow-mo. Square replaces old rows. |
| 10 | Moving shots | 25 | Drive and shoot, swipe where it missed. The lead corrects itself after each call. |

## Time of flight

t = sqrt(2 (R tan(angle) - 24.1 in) / 386 in/s²), with the launch angle from the hood. If the hood stops are not saved, it uses the flywheel speed instead. The swipes in step 10 correct the rest (air drag, angle error).

## Very fast driving (moving shots ON)

The robot holds the ball and fires when the shot is good again:
- over 15 in/s strafing or driving (setting `maxMovingShotInPerSec`), over 45 deg/s turning, or both at once;
- accelerating over 30 in/s², or turning faster by over 180 deg/s²;
- a lead over 15 deg, or an expected miss over 3 in (about 33 in/s at a 0.6 s flight);
- old target (over 0.25 s), or the camera and odometry disagree by over 20 deg.

With moving shots OFF (the default) it shoots as it did on Saturday, with no lead.

## Not run on the robot yet

The launch angles and the release height come from the CAD. Setups 2, 3 and 5 are not in the list; run them on their own if needed.
