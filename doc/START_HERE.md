# START HERE: set up, tune and drive the robot (Dec 2026)

> **Short on time?** [TONIGHT_TUNING.md](TONIGHT_TUNING.md) has only the steps needed for auto aim and pollen shots.

This is the only guide you need. Do the parts in order. Every step says **what to press**, **what you should see**, and **what to do if it goes wrong**.

**This event:**
- **Pollen only.** Every ball in the robot is treated as pollen. Nobody has to pick a ball type.
- **No shooting while moving.** Stop the robot, then shoot. If you hold R1 while driving, the robot waits until it is still.
- Both are set in one file, `TeamCode/.../match/GameScope.java`. Don't change it.

**Buttons:** all button names are PS5: Cross ✕, Circle ○, Square □, Triangle △, L1, R1, L2, R2, Create (the small button left of the touchpad), Options (right of the touchpad), and the touchpad itself.

**On the Driver Hub,** "INIT" is the first button you press after picking a program. "START" is the play ▶ button. "STOP" is the square ■ button, and it always stops everything.

---

## Part 0. Using the Driver Hub (read this first)

The **Driver Hub** is the small tablet the drivers hold. The **Control Hub** is the box on the robot. They talk over Wi-Fi.

**Turn on and connect**
1. Put a charged battery in the robot and turn the robot's power switch on. The Control Hub light turns green after about 30 seconds.
2. Turn on the Driver Hub (hold its power button). It opens the **Driver Station** app by itself.
3. Wait until the top of the screen shows the robot's name and a **green** connection. A **red** one means it's not connected: wait, or restart both.
4. Plug the two PS5 controllers into the Driver Hub's USB ports.

**Tell it which controller is which (every time you plug them in)**
- **Driver 1:** hold **Options + Cross** on that controller. The Driver Hub shows a "User 1" controller icon.
- **Driver 2:** hold **Options + Circle** on the other controller. It shows "User 2".
- If the robot doesn't react to a controller, do this again.

**Run a program**
1. Tap the **left arrow** (Autonomous list) or the **right arrow** (TeleOp list) at the top.
2. Tap the program name, for example **BIOBUZZ Match**.
3. Press **INIT**. The program loads and the screen shows its setup questions. **Nothing moves during INIT.**
4. Press the **START ▶** button. Now it runs.
5. Press **STOP ■** to end it. **STOP always stops everything. Use it any time something looks wrong.**

**The screen.** The big text area (the "telemetry") is where every program talks to you. Read it. It tells you what to press next and what's wrong.

**The three dots ⋮ menu** (top right) has **Configure Robot** (Part A), **Settings**, and **Restart Robot**. If anything acts strange, **Restart Robot** fixes most things.

**Battery:** the voltage is shown at the top. Under **12.5 V**, swap the battery before tuning or a match.

---

## Part A. The robot configuration ("config")

### What is a config?

The Control Hub doesn't know what is plugged into each port. The config is a list that tells it, for example, "Motor port 0 is a motor called `flywheel`". The code looks for these exact names. **A wrong name or a wrong type means that part doesn't work.**

Names are **case-sensitive**: `frontLeft` works, but `FrontLeft` and `frontleft` don't.

### The list

The robot was **rewired in Dec 2026**, so the port numbers are whatever each cable is really plugged into now. Follow each cable from the part to the hub, write the port in the last column, and use that in the config.

| Name (type exactly) | Type to pick on the Driver Hub | Part | Port (write it in) |
|---|---|---|---|
| `frontLeft` | goBILDA 5202/3/4 series (motor) | front left wheel | |
| `backLeft` | goBILDA 5202/3/4 series | back left wheel | |
| `frontRight` | goBILDA 5202/3/4 series | front right wheel | |
| `backRight` | goBILDA 5202/3/4 series | back right wheel | |
| `flywheel` | goBILDA 5202/3/4 series | shooter wheel motor | |
| `intake` | goBILDA 5202/3/4 series | intake motor | |
| `transfer` | goBILDA 5202/3/4 series | motor that moves balls up | |
| `hood` | Servo | shot-angle servo | |
| `compression` | Servo | squeeze-plate servo | |
| **`pinion`** | **Continuous Rotation Servo** ⚠️ | turret Axon | |
| `turretAbsEncoder` | Analog Input | turret HexBore encoder | |
| `colorSensor` | REV Color Sensor V3 | sensor at the ramp | I2C bus: |
| `pinpoint` | goBILDA Pinpoint Odometry Computer | odometry computer | I2C bus: |
| `imu` | (already there by itself) | inside the Control Hub | Control Hub I2C 0 |
| `limelight` | Limelight3A (it appears after **Scan**) | camera | Control Hub USB |

Easiest way to find a motor's port: make the config with your best guess, then run Self-Check with **Square** (robot on blocks). It spins one motor at a time and names it, so a wrong guess shows up as the wrong part moving. Swap the names and run it again.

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
| 1 MOTOR DIRECTIONS | Robot on blocks. D-pad up/down picks a motor, hold Cross to spin it. Went backwards? Press Square to flip it. | Skip the **wheels** here: Tune: Everything step 2 does them. Use this page only for intake / transfer / flywheel directions. |
| 2 PINPOINT | Press Circle, push the robot 2 ft forward, press Cross. Press Circle, push it 2 ft left, press Triangle. | Already done. |
| 3 HOOD + COMPRESSION | D-pad up/down picks HOOD or POLLEN compression (ignore OPEN: pollen only, the plate never moves). Left/right moves it. Cross powers it. **Square saves.** | Already done. |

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
| 2 | **Wheel directions** | **robot ON BLOCKS**, Setup 1 with no FAIL | See below. Saves for the match, the autos and Pedro. |
| 3 | Flywheel speed control | robot still, flywheel clear | Press Cross and wait about a minute. It saves itself. |
| 4 | **Turret setup (4b)** | **robot ON BLOCKS**, `pinion` = CR servo | See below. **Must be redone** after the HexBore change. |
| 5 | Turret smoothness (4c) | on blocks | Hold Cross, then hold Square, then Options. |
| 6 | Intake + transfer + feeder | on blocks, pollen balls | Follow the screen. Options saves. |
| 7 | Ball counter | optional | Skipped unless you pick it. Fine to leave off. |
| 8 | Camera + HIVE | on the field, tape measure | Follow the screen. Options saves. |
| 9 | **Pollen shots** | on the field, 5+ pollen, a watcher | See below. |

**Step 2, wheel directions, in detail.** Robot on blocks, all four wheels off the floor. "Forward" means the wheel would drive the robot forward: the **top of the wheel moves toward the front** of the robot.
1. Click the touchpad. The screen names the next wheel (for example **FRONT LEFT, 'frontLeft'**), then that wheel alone spins for about a second.
2. Answer: **Cross** = it rolled FORWARD. **Circle** = it went BACKWARD (it gets flipped). **Triangle** = spin it again.
3. **Square** = a *different* wheel moved. Then press the D-pad for the wheel that really moved: **up** = front left, **right** = front right, **left** = back left, **down** = back right. That means the names are on the wrong ports in the config. The screen says exactly which two names to swap, and **nothing is saved** until the config is fixed and the step is redone.
4. After all four, all the wheels spin together. If they all roll forward, press **Cross** to save. **Circle** checks each wheel again.

**Step 4, turret setup, in detail.** **Create** = emergency stop at any time. **L1/R1** go to the next or previous part.
1. **BACKEND:** D-pad until it says **"Axon CR + HexBore"**.
2. **BAND:** hold **R2**. The turret turns slowly. Let go when Band shows a wrap, then press **Cross**.
3. **NEUTRAL:** press **Cross** and watch. It finds the smallest power that moves the turret.
4. **DIRECTION:** hold **R2** a moment and let go. Press **Cross** if the turret turned LEFT, or **Circle** if it turned RIGHT.
5. **ZERO:** use the left stick to put the turret exactly on its **centre mark**, then press **Triangle**.
6. **RATIO:** use the left stick to go to the **90° left** mark, then press **Cross**.
7. **LIMITS:** **hold R2**: the turret creeps left until it stops by itself. Then **hold L2** for the right. Letting go stops it at once.
8. **VERIFY:** press **Cross**. It moves to 0, +30, 0, -30, 0 and shows how close it got.
9. "Still needed" says **nothing**, so press **Options** to save.

**Step 9, pollen shots, in detail.**
1. Drive (slowly) to a spot 3-4 ft from the HIVE and **stop**.
2. Press **L1** to load one ball, then **R2** to fire.
3. Say where it went. **Click the touchpad** = MADE. **Swipe** up = long, down = short, left or right = missed to that side.
4. Take about 3 shots per spot, then move. Use 3-5 spots from close to far.
5. Press **Options twice** to save the table, then use **two fingers for 1 s** to finish.

### Step 4. Pre-Match Check

Run **Pre-Match Check (read-only)**. Nothing moves. Everything should say READY. Anything else tells you which step to redo.

---

## Part D. Running an autonomous (the first 30 seconds of a match)

There are two autos. Both switch to **BIOBUZZ Match** by themselves when they finish.

| Auto | What it does |
|---|---|
| **BIOBUZZ Auto: Preload + Park** | Shoots the preloaded pollen, then drives a fixed path to park. **Use this one.** |
| **BIOBUZZ Auto: Leave + Park** | Only drives out and parks (no shooting). Backup if the shooter or turret has trouble. |

**Before the match:**
1. **Place the robot** square against the wall (the screen tells you where for Preload + Park: back on the near wall, 3rd tile column from your alliance's base wall, facing the HIVE).
2. **Turret on its centre mark.**
3. Load the pollen preload. Don't let it touch the flywheel.
4. On the Driver Hub: **left arrow** (Autonomous), then pick the auto and press **INIT**.
5. **Alliance:** press **Square = BLUE** or **Circle = RED** on driver 1's controller. Check the screen shows the right colour. If it says `ALLIANCE NOT PICKED`, you didn't press it.
6. **Turret centre:** press **Create**. The line `TURRET ON ITS CENTRE MARK, then press CREATE` goes away.
7. **Preload count:** press **R1** until it matches the number of balls loaded.
8. *Leave + Park only:* D-pad up/down sets how far forward (inches) and left/right how far sideways. **Options** saves these numbers.
9. Put the controller down. **Don't press START yourself in a real match:** the field timer does it. In practice, press START.

**After the auto:** the Driver Hub has already picked **BIOBUZZ Match**. Press **INIT**, check the alliance, and press **Create** if the turret asks. Press START when the TeleOp period begins.

---

## Part D2. Driving a match (BIOBUZZ Match)

1. Pick **BIOBUZZ Match** (right arrow, TeleOp list), then INIT.
2. Press **Square = BLUE / Circle = RED**. With the turret on its mark, press **Create**.
3. Press START. Then:
   - **Drive:** the left stick moves (forward, back, sideways) and the right stick turns. Hold **L1** for slow, careful driving.
   - **Pick up balls:** hold **R2** (intake on). Tap **Cross** to keep the intake on without holding.
   - **Shoot:** drive in range of the HIVE, **stop**, and **hold R1**. The turret aims by itself and each ball fires when the flywheel is ready. Keep holding until the robot is empty.
   - **Stuck ball:** hold **L2** to run everything backwards.
   - **Camera can't see the HIVE?** Hold **Square** for a manual shot (fires wherever the turret is pointing).
   - **Something wrong:** **Circle** cancels shooting. **Create + Circle** is an emergency stop for the turret, flywheel and ball path (press again to release). **STOP ■** on the Driver Hub stops everything.
4. The controller **rumbles** when the robot is ready to shoot, when the turret reaches its limit, or when the camera loses the target.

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
| Turret aims the wrong way or drifts | Turret not on the centre mark at INIT: STOP, put it on the mark, INIT, press Create. Still wrong? Redo Tune: Everything step 4. |
| `turretAbsEncoder` number doesn't change | HexBore cable unplugged, or on the other number of that analog port (Part A tip). |
| R1 doesn't shoot | Look at the screen: "STOP TO SHOOT" means the robot is still moving. "NOT CALIBRATED" means do BIOBUZZ Tuning page 3. No HIVE seen: use Square for a manual shot. |
| Shots land long or short at one distance | Redo Tune: Everything step 9 at that distance. |
| "Not set up yet: ..." on the INIT screen | It names the step to do. |

**Programs on the Driver Hub.** Everything you see is used. The old setup programs were deleted in Dec 2026 (they are still in the git history).
- TeleOp list: BIOBUZZ Match, BIOBUZZ Tuning, Pre-Match Check, Tune: Everything, Setup 1, 2, 4b, 4c, 6, 7, 7b, 8.
- Autonomous list: Preload + Park, Leave + Park.
