# Tonight's tuning: auto aim + pollen shots

Only what's needed to aim by itself and shoot pollen standing still.
About 1 to 1.5 hours.

**Buttons** are PS5: Cross ✕, Circle ○, Square □, Triangle △, L1, R1, L2, R2.
**Create** is the small button left of the touchpad. **Options** is right of it.
"Click the touchpad" = press it down.
"Two fingers 1 s" = two fingers on the touchpad for 1 second.

**On the Driver Hub:** pick a program, press **INIT**, then press **▶** to start.
**■ STOP always stops everything.** Use it any time.

---

## Before you start

- Battery over **12.5 V** (top of the Driver Hub screen). If not, swap it.
- Setup 1 passed with **no FAIL** (already done tonight).
- Have ready: blocks to lift the robot, 6+ pollen balls, a tape measure, a phone with an angle app, the HIVE on the floor.

---

## Part 1. Intake, transfer and flywheel directions (3 min)

**Program:** BIOBUZZ Tuning.

**Set up:** robot **on blocks**, hands clear.

1. INIT, then ▶.
2. It opens on page **1 MOTOR DIRECTIONS**. (L1 / R1 change pages.)
3. **D-pad up/down** picks a motor. Do **intake**, **transfer**, **flywheel**.
4. **Hold Cross** to spin it. Watch it.
5. Wrong way? Press **Square**. The screen says **"flipped and saved"**.
   - Intake should pull balls **in**.
   - Transfer should move balls **up**.
   - Flywheel should throw balls **out**.
6. Press ■ STOP.

Skip the four wheels here. Part 2 does them.

---

## Part 2. Tune: Everything

**Program:** Tune: Everything (2 h).

1. INIT.
2. **Pick the alliance now:** Create + Square = BLUE, Create + Circle = RED.
3. Press ▶.

Each step shows **WHY / YOU NEED / HOW / DONE WHEN** at the bottom of the screen.
**Click the touchpad** to begin a step.

### Do these steps. Skip the rest.

| Step | Do it? |
|---|---|
| 1 Touchpad check | **DO** |
| 2 Wheel directions | **DO** |
| 3 Flywheel speed control | **DO** (2 min, automatic) |
| 4 Turret setup | **DO** (most important) |
| 5 Turret smoothness | SKIP |
| 6 Intake + transfer + feeder | SKIP |
| 7 Ball counter | SKIP (skips itself) |
| 8 Camera + HIVE | **DO** (auto aim needs it) |
| 9 Pollen shots | **DO** |

**To skip a step:** when it starts, put **two fingers on the touchpad for 1 s**.

If a step says it's already done and you need it again, press ■ STOP, then INIT. On the list, use the **D-pad** to go to it and press **Cross** (it shows REDO).

---

### Step 1. Touchpad check (1 min)

**Set up:** just the controller.

1. Swipe **up** once (one finger, quick, lift it).
2. Swipe **right** once.
3. **Click** the touchpad.

**Worked:** the screen says **"touchpad ok"**.
**Didn't:** it says "did not see a clear swipe". Swipe again, faster and straighter.

---

### Step 2. Wheel directions (3 min)

**Set up:** robot **on blocks**, all 4 wheels off the floor.
"Forward" = the **top of the wheel** moves toward the **front** of the robot.

1. Click the touchpad.
2. The screen names a wheel, then **only that wheel** spins.
3. Answer:
   - **Cross** = it went forward.
   - **Circle** = it went backward (the code flips it).
   - **Triangle** = spin it again.
   - **Square** = a **different** wheel moved.
4. If you pressed Square, press the D-pad for the wheel that really moved:
   up = front left, right = front right, left = back left, down = back right.
5. After all 4, **all four spin together**. All forward? Press **Cross**.

**Worked:** the screen says **SAVED**.
**Didn't:**
- "NOT SAVED: names are on the wrong ports". The screen says which two names to swap. Fix them on the Driver Hub (⋮ → Configure Robot → Edit → swap the names → Save), then redo this step.
- Not all four went forward at the end? Press **Circle** and answer each wheel again.

---

### Step 3. Flywheel speed control (2 min)

**Set up:** robot still, nothing touching the flywheel, no balls in it.

1. Click the touchpad.
2. Press **Cross**. Stand back. It runs by itself for about a minute.

**Worked:** the screen says **SAVED**. The light goes purple, with 2 rumbles.
**Didn't:** it shows a reason. "Wait for the flywheel to stop": wait, then press Cross again.

---

### Step 4. Turret setup (15 min). The most important one.

**Set up:** robot **on blocks**, turret free to turn, cables loose.
**Create = emergency stop** at any time (press again to release).
**L1 / R1** = previous / next part. The part name is at the top.

1. **BACKEND:** D-pad up/down until it says **Axon CR + HexBore**.
2. **BAND:** turret near centre. **Hold R2**: it turns slowly. Let go when "Band" shows a wrap. Press **Cross**.
3. **NEUTRAL:** press **Cross**. Watch: it finds the smallest power that moves it.
4. **DIRECTION:** hold **R2** for a moment, then let go.
   Turret turned **LEFT** → **Cross**. Turned **RIGHT** → **Circle**.
5. **ZERO:** left stick moves the turret. Put it **exactly on its centre mark**. Press **Triangle**.
6. **RATIO:** left stick to the **90° LEFT** mark. Press **Cross**.
7. **LIMITS:** **hold R2**. It creeps left and stops by itself. Let go.
   Then **hold L2**. It creeps right and stops. Let go.
8. **VERIFY:** press **Cross**. It moves 0, +30, 0, -30, 0.
9. **"Still needed" says nothing** → press **Options**.

**Worked:** the screen says SAVED, and the next step starts.
**Didn't:**
- Turret doesn't move at all: check `pinion` is a Continuous Rotation Servo in the config, and that the e-stop isn't on (press Create).
- "Angle unknown" on LIMITS: go back (L1) and redo DIRECTION, ZERO and RATIO.
- "Still needed" lists something: L1/R1 to that part and do it.

**From now on, every time any program starts:** the turret must be **on its centre mark** when you press INIT. Then press **Create** (or Triangle) when the screen asks.

---

### Step 8. Camera + HIVE (15 min). Auto aim won't work without it.

**Set up:** robot on the floor, **facing the HIVE** about 4-5 ft away, turret on its centre mark.
When the screen asks, press **Triangle** (turret on its mark), then click the touchpad.
**L1 / R1** change pages. **Options** saves.

**Page 1 GEOMETRY.** Measure, then type the numbers in:
D-pad up/down picks a line. D-pad left/right changes the number.
- **pitch up:** how far the camera tilts up, in degrees (angle app on the camera).
- **camera forward / left / up of pivot:** inches from the turret's turning centre to the camera lens.
- **pivot forward / left of robot centre:** inches from the robot's centre to the turret's turning centre.
- Leave **yaw trim** at 0.

**Page 2 ORIENTATION.**
- Turn the robot so the HIVE is **clearly LEFT** of the turret. Press **Cross**.
- Turn it so the HIVE is **clearly RIGHT**. Press **Circle**.
- It must say **Orientation VERIFIED**.
- It says **"Disagreed"**? Press **Options**, then do both sides again.

**Page 3 TILT.** One person at the HIVE.
- Tip the HIVE so the CELL facing the robot is **UP**. **Hold Square** for 2 s.
- Tip it so that CELL is **DOWN**. **Hold Circle** for 2 s.
- That side shows **(taught)**.

**Page 4 AIM POINT.**
- Measure with a tape from the **middle of the tag group** to the **opening of the UP CELL**.
- **Sideways:** D-pad left/right (left is +).
- **Depth:** D-pad up/down (away from the robot is +).
- "Shootable now" should say **YES** when the robot faces the HIVE.

Press **Options**.

**Worked:** **"Still needed: nothing"** and it saves.
**Didn't:** "Still needed" says what's missing. Go to that page with L1/R1.

---

### Step 9. Pollen shots (30 min). Include the auto's start spot!

**Set up:** on the field. 6+ pollen balls. One person watches where each ball lands.

**Controls:**
- **Left stick** drives slowly. **Right stick** turns. The turret aims by itself.
- **L1** = load one ball. **R2** = fire. (It waits until the flywheel is at speed.)
- After each shot, call it:
  - **Click** the touchpad = it went **IN**.
  - **Swipe up** = too long. **Swipe down** = too short.
  - **Swipe left / right** = missed to that side.

**Spot A: the auto's start spot (do this first!).**
The auto shoots from where it starts. If this distance isn't saved, the auto **skips its shot**.
1. Put the robot exactly where the auto starts: back against the near wall, 3rd tile column from your alliance's base wall, facing the HIVE.
2. Don't move it. Fire and call **5-6 shots**. Use the speed and hood the screen suggests.
3. Press **Options**. If it says **PROPOSE**, press **Options again** within 3 s.
4. The screen says **"TABLE UPDATED at __ in"**.
5. It says "No proposal"? Take 2-3 more shots and try Options again.

**Spots B and C:** about 5 ft and 7 ft from the HIVE. Same as above: stop, 5-6 shots, Options twice.

**When finished:** two fingers on the touchpad for 1 s.

---

## Part 3. Check it

1. Run **Pre-Match Check (read-only)**. Nothing moves. It should say **READY**. If not, it names what to fix.
2. Test the auto **BIOBUZZ Auto: Preload + Park**:
   - Put the robot at the start spot, turret on its mark.
   - Load the pollen preload.
   - INIT. Press **Square** (blue) or **Circle** (red). Press **Create** (turret centre). Press **R1** until the preload count is right.
   - Press ▶. It should shoot, then drive and park.
3. Test **BIOBUZZ Match:** INIT, alliance, Create, ▶.
   Drive near the HIVE, **stop**, **hold R1**. The turret aims and fires.

## If something's wrong

| You see | Do this |
|---|---|
| Turret aims the wrong way | It wasn't on its centre mark at INIT. STOP, put it on the mark, INIT, press Create. |
| R1 doesn't shoot, "STOP TO SHOOT" | The robot is still moving. Stop completely. |
| R1 doesn't shoot, "outside the measured shots" | Add a shot spot at that distance (Step 9). |
| Auto doesn't shoot | Step 9 Spot A wasn't saved, or the turret wasn't centred at INIT. |
| A wheel drives backwards | Redo Step 2. |
| Camera can't see the HIVE in a match | Hold **Square** for a manual shot. |
