# START HERE: set up, tune and drive the robot (Dec 2026)

This is the only guide you need. Do the parts in order. Every step says **what to press**, **what you should see**, and **what to do if it goes wrong**.

**This event:**
- **Pollen only.** Every ball in the robot is treated as pollen. Nobody has to pick a ball type.
- **No shooting while moving.** Stop the robot, then shoot. If you hold R1 while driving, the robot waits until it is still.
- Both are set in one file, `TeamCode/.../match/GameScope.java`. Don't change it.

**Buttons:** all button names are PS5: Cross ✕, Circle ○, Square □, Triangle △, L1, R1, L2, R2, Create (the small button left of the touchpad), Options (right of the touchpad), and the touchpad itself.

**On the Driver Hub,** "INIT" is the first button you press after picking a program. "START" is the play ▶ button. "STOP" is the square ■ button, and it always stops everything.

---

## Part A. The robot configuration ("config")

### What is a config?

The Control Hub doesn't know what is plugged into each port. The config is a list that tells it, for example, "Motor port 0 is a motor called `flywheel`". The code looks for these exact names. **A wrong name or a wrong type means that part doesn't work.**

Names are **case-sensitive**: `frontLeft` works, but `FrontLeft` and `frontleft` don't.

### The list

| Name (type exactly) | Type to pick on the Driver Hub | Where it is plugged in |
|---|---|---|
| `flywheel` | goBILDA 5202/3/4 series (motor) | Control Hub, Motor 0 |
| `intake` | goBILDA 5202/3/4 series | Control Hub, Motor 1 |
| `backLeft` | goBILDA 5202/3/4 series | Control Hub, Motor 2 |
| `frontLeft` | goBILDA 5202/3/4 series | Control Hub, Motor 3 |
| `frontRight` | goBILDA 5202/3/4 series | Expansion Hub, Motor 0 |
| `backRight` | goBILDA 5202/3/4 series | Expansion Hub, Motor 1 |
| `transfer` | goBILDA 5202/3/4 series | Expansion Hub, Motor 2 |
| `hood` | Servo | Control Hub, Servo 0 |
| `compression` | Servo | Control Hub, Servo 1 |
| **`pinion`** | **Continuous Rotation Servo** ⚠️ | Control Hub, Servo 5 |
| `turretAbsEncoder` | Analog Input | the Analog port the HexBore encoder cable is in |
| `colorSensor` | REV Color Sensor V3 | Control Hub, I2C Bus 3 |
| `pinpoint` | goBILDA Pinpoint Odometry Computer | the I2C bus the Pinpoint is plugged into |
| `imu` | (already there by itself) | Control Hub, I2C Bus 0 |
| `limelight` | Limelight3A (it appears after **Scan**) | Control Hub USB |

> ⚠️ **The turret servo `pinion` MUST be "Continuous Rotation Servo", not "Servo".** The turret Axon was reprogrammed to continuous rotation (CR) mode, so when it gets power it spins and keeps spinning. If the config says "Servo", the turret won't move and Self-Check shows **WRONG TYPE**.
>
> If the Axon is ever swapped for a new one, the new one must be flashed to CR mode with the Axon programmer (file `Axon_MAX_MK2_CR_Mode.sfm`) **before** it goes on the robot.

> **`turretAbsEncoder` tip:** each analog connector carries two port numbers (for example 0 and 1). If Self-Check shows a number that doesn't change when you turn the turret by hand, change the port number in the config to the other one of that pair.

### How to change the config on the Driver Hub

1. Turn the robot on and wait until the Driver Hub shows it's connected.
2. Tap the **three dots ⋮** (top right), then **Configure Robot**.
3. Tap the config that is in use, then **Edit**. (If there is none, tap **New** and then **Scan**.)
4. Tap **Control Hub Portal**, then **Control Hub** (or **Expansion Hub 2** for the Expansion Hub lines).
5. Tap **Motors**, **Servos**, **Analog Input Devices** or **I2C Bus N**. For each port in the list, pick the **type** from the dropdown and type the **name**. Tap **Done**.
6. Keep tapping **Done** until you're back at the top, then tap **Save**. Keep the same file name.
7. Make sure that config is the **active** one (its name shows at the top). The robot restarts by itself.

### Check it: Setup 1

1. Pick **Setup 1: Robot Self-Check**, press INIT, then START ▶.
2. Press **Cross ✕**. Nothing moves.
3. The first line says **ALL GOOD** or how many problems there are.
   - Each **FAIL** line says exactly what to add or change, with the name, type and port.
   - **WRONG TYPE** means the name is right but the type is wrong. Fix the type in the config.
4. Fix, save, and press Cross again until it says **ALL GOOD**.
5. Put the **robot on blocks** (wheels off the floor), then press **Square □**. Each motor spins for a moment, and each line says which way it should go.

---

## Part B. Put the code on the robot

On the team laptop in Android Studio: plug the laptop into the Control Hub (USB-C), pick **TeamCode** at the top, and press the green **Run ▶**. Wait for "Install successfully finished". The Driver Hub reconnects by itself.

Your saved tuning (colours, shots, turret, everything) is kept when you install new code.

---

## Part C. Tuning (do it once, then only when something changes)

Charge the battery first (over 12.5 V). Tuning on a flat battery gives wrong numbers.

### Step 1. BIOBUZZ Tuning, pages 1-3 (about 10 min, only if not done before)

Pick **BIOBUZZ Tuning**, then INIT and START. **L1 / R1** change the page. Each page says on screen what to do.

| Page | What you do | Skip it when |
|---|---|---|
| 1 MOTOR DIRECTIONS | Robot on blocks. D-pad up/down picks a motor, hold Cross to spin it. Went backwards? Press Square to flip it. | It was done before and no motor wires were swapped. |
| 2 PINPOINT | Press Circle, push the robot 2 ft forward, press Cross. Press Circle, push it 2 ft left, press Triangle. | Already done. |
| 3 HOOD + COMPRESSION | D-pad up/down picks HOOD, POLLEN compression, or OPEN compression. Left/right moves it. Cross powers it. **Square saves.** | Already done. |

Pages 5 and 6 are old. Skip them, because Tune: Everything does the turret and the shots.

### Step 2. Setup 2: Color Sensor Teach (2 min)

1. INIT, START.
2. Take every ball out, then press **Square**.
3. Hold a pollen ball at the sensor hole and press **Cross**. Do this 3-5 times, turning the ball a little each time.
4. Press **Triangle** to save.
5. Check it: with the ball at the hole, "Reads as" says **POLLEN**. Without the ball it says **no ball**.

### Step 3. Tune: Everything (the guided tutorial, about 1.5 h)

Pick **Tune: Everything (2 h)**, then INIT. **Pick the alliance now:** Create + Square = BLUE, Create + Circle = RED. Then press START.

At the bottom of the screen, every step shows:
- **WHY** it matters,
- **YOU NEED**: what to set up first,
- **HOW**: the buttons,
- **DONE WHEN**: how you know it worked.

**Click the touchpad** (press it down) to begin a step. **Two fingers on the touchpad for 1 second** finishes or skips a step. When a step saves, the next one starts after 5 s.

Steps that are already saved are **skipped automatically**. To redo one, go to it with the D-pad on the INIT screen and press **Cross** (it shows REDO).

| # | Step | You need | In short |
|---|---|---|---|
| 1 | Touchpad check | controller | Swipe up, swipe right, click. |
| 2 | Flywheel speed control | robot still, flywheel clear | Press Cross and wait about a minute. It saves itself. |
| 3 | **Turret setup (4b)** | **robot ON BLOCKS**, `pinion` = CR servo | See below. **Must be redone** after the HexBore change. |
| 4 | Turret smoothness (4c) | on blocks | Hold Cross, then hold Square, then Options. |
| 5 | Intake + transfer + feeder | on blocks, pollen balls | Follow the screen. Options saves. |
| 6 | Ball counter | optional | Skipped unless you pick it. Fine to leave off. |
| 7 | Camera + HIVE | on the field, tape measure | Follow the screen. Options saves. |
| 8 | **Pollen shots** | on the field, 5+ pollen, a watcher | See below. |

**Step 3, turret setup, in detail.** **Create** = emergency stop at any time. **L1/R1** go to the next or previous part.
1. **BACKEND:** D-pad until it says **"Axon CR + HexBore"**.
2. **BAND:** hold **R2**. The turret turns slowly. Let go when Band shows a wrap, then press **Cross**.
3. **NEUTRAL:** press **Cross** and watch. It finds the smallest power that moves the turret.
4. **DIRECTION:** hold **R2** a moment and let go. Press **Cross** if the turret turned LEFT, or **Circle** if it turned RIGHT.
5. **ZERO:** use the left stick to put the turret exactly on its **centre mark**, then press **Triangle**.
6. **RATIO:** use the left stick to go to the **90° left** mark, then press **Cross**.
7. **LIMITS:** **hold R2**: the turret creeps left until it stops by itself. Then **hold L2** for the right. Letting go stops it at once.
8. **VERIFY:** press **Cross**. It moves to 0, +30, 0, -30, 0 and shows how close it got.
9. "Still needed" says **nothing**, so press **Options** to save.

**Step 8, pollen shots, in detail.**
1. Drive (slowly) to a spot 3-4 ft from the HIVE and **stop**.
2. Press **L1** to load one ball, then **R2** to fire.
3. Say where it went. **Click the touchpad** = MADE. **Swipe** up = long, down = short, left or right = missed to that side.
4. Take about 3 shots per spot, then move. Use 3-5 spots from close to far.
5. Press **Options twice** to save the table, then use **two fingers for 1 s** to finish.

### Step 4. Pre-Match Check

Run **Pre-Match Check (read-only)**. Nothing moves. Everything should say READY. Anything else tells you which step to redo.

---

## Part D. Every match

1. Pick the auto: **BIOBUZZ Auto: Preload + Park** (or Leave + Park), then INIT.
2. Pick the alliance: **Square = BLUE, Circle = RED**. Check the screen shows the right one.
3. **Turret on its centre mark, then press Create.** The screen says `TURRET ON ITS CENTRE MARK, then press CREATE` until you do. The turret counts its turns from this point, so if it's not on the mark it aims wrong all match.
4. Preload: **R1** sets how many balls are loaded (they are always pollen).
5. After auto, **BIOBUZZ Match** is picked by itself. Press INIT, check the alliance (Square BLUE / Circle RED), and press **Create** if the turret asks again.

---

## Part E. Controls in BIOBUZZ Match

### Driver 1 (can play the whole match alone)

| Button | Does |
|---|---|
| Left stick / right stick | Drive / turn. **L1** = slow, precise driving. |
| **R2** (hold) | Intake. **Cross** keeps the intake on. **L2** runs everything backwards. |
| **R1** (hold) | **SHOOT**: spins up, the turret aims, and it fires each ball when ready. **Stop the robot first.** |
| Square (hold) | Manual shot (camera trouble): fires when the flywheel is at speed. |
| Triangle | Flywheel pre-spin on/off. |
| Circle | Cancel: no more feeding, flywheel off. |
| D-pad up | Turret auto aim on/off. |
| R3 (hold) | The robot may turn to keep the HIVE in the turret's reach. |
| **Create + Circle** | **EMERGENCY STOP** of turret, ball path and flywheel. Press again to release. |

### Driver 2 (optional): turret control

| Button | Does |
|---|---|
| **Push the left stick sideways** | **Driver 2 takes the turret** (2 rumbles). Left stick turns it. |
| D-pad left / right | Small turret nudges (while driver 2 has it). |
| Cross (hold) | Turret back to centre (while driver 2 has it). |
| Right stick up/down | Hood trim (while driver 2 has it). |
| **R1** (either driver) | Fire, while driver 2 has the turret. |
| **Triangle** | **Give the turret back to auto aim.** |
| Create (Share) | **EMERGENCY STOP**. Press again to release. |

When driver 2 is *not* steering the turret, their buttons call each shot for the log: Cross made, Circle missed, D-pad up long, D-pad down short, D-pad left/right.

---

## Part F. Something's wrong

| You see | Do this |
|---|---|
| Self-Check: `FAIL: ADD it ...` | Add that name and type to the config (Part A). |
| Self-Check: `WRONG TYPE` on `pinion` | Change `pinion` to **Continuous Rotation Servo**, then Save and activate. |
| Turret doesn't move at all | `pinion` type (above), the Axon in CR mode, the servo cable on Servo 5, or the e-stop is on (Create + Circle releases it). |
| Turret aims the wrong way or drifts | Turret not on the centre mark at INIT: STOP, put it on the mark, INIT, press Create. Still wrong? Redo Tune: Everything step 3. |
| `turretAbsEncoder` number doesn't change | HexBore cable unplugged, or on the other number of that analog port (Part A tip). |
| R1 doesn't shoot | Look at the screen: "STOP TO SHOOT" means the robot is still moving. "NOT CALIBRATED" means do BIOBUZZ Tuning page 3. No HIVE seen: use Square for a manual shot. |
| Shots land long or short at one distance | Redo Tune: Everything step 8 at that distance. |
| "Not set up yet: ..." on the INIT screen | It names the step to do. |

To see the old, hidden setup programs again, delete the `@Disabled` line at the top of their file.
