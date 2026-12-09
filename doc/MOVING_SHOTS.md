# Moving shots (M1-M5)

Written Dec 9, 2026. **Nothing here has run on the robot yet.** Desktop tests only
(`test/ShootWhileMovingScenarios.java`, 81 checks, plus the full suite).

## The switch

Everything that aims or feeds differently while driving sits behind one saved setting,
`movingShots`, which is **OFF by default**. With it OFF the shot planner gives exactly the
Phase 3 answer (a test compares the two plan by plan), so Saturday's stationary shooting is
unchanged. Turn it on only in **Setup 9: Moving Shots**, page 2 (hold Triangle 1 s).

The one thing that is on by default is the **manual wrong-way guard** (M4 below). It only
refuses a manual shot when the camera sees our own HIVE right now and the turret points more
than 30 deg away from it. Setup 9 page 2, Circle, sets it to 45 deg or off.

## The pieces

**M1 Virtual-target aiming** (`scoring/VirtualTargetSolver.java`, used by `JointShotOptimizer`).
The ball keeps the robot's velocity, so we aim at the HIVE minus (robot velocity x time in the
air). The time depends on the distance, so it iterates up to 6 times until the aim point moves
less than 0.25 in. It includes the release delay, the turret pivot moving when the robot spins,
and the muzzle offset. The rpm/hood come from the shot map at the new (virtual) distance. It
refuses, and the robot does not shoot, when: there is no flight time for that distance, it does
not settle, or the lead would be over 15 deg. Only used above 3 in/s or 10 deg/s of turning;
slower drift uses the Phase 3 path as before. The existing limits still apply: top validated
speed (`maxMovingShotInPerSec`, 15 in/s), and diagonal / drive-and-turn shots stay blocked until
`movingCombinedOk` is set.

**M2 Flight-time table** (`scoring/FlightTimeTable.java`, saved as `biobuzz_flight_times.txt`).
Distance to time of flight, per ball type. Fill it in Setup 9 page 1 from slow-motion phone
video of stationary shots: count frames from the ball leaving the flywheel to reaching the
opening, pick the video's frame rate, save. It interpolates between rows and never guesses past
6 in beyond the first or last row. Implausible values (under 0.05 s, over 2 s) are refused.

**M3 Turret feedforward.** Already in the code from Phase 3 (R08): `TurretSystem.targetRate`
feeds the turret the opposite of the robot's turn rate, plus the sideways sweep of the HIVE
bearing while strafing. It is used on the CR (250 deg) turret path through the unwind planner,
which keeps the existing limits and never unwinds the long way. The positional-servo path does
not use it. New tests check the signs.

**M4 Fire gate** (`scoring/FireGate.java`). The last check before a feed.
- Automatic shots, robot still or moving shots OFF: nothing new. Phase 3 already requires a
  fresh, shootable sighting of our own alliance's tags, aim error inside 0.8-4 deg, and the
  turret moving under 40 deg/s. An unpicked alliance means no target.
- Automatic shots, moving and ON: also needs Pinpoint, a camera sighting under 0.25 s old
  (memory is not enough), acceleration under 30 in/s^2 and turn-rate change under 180 deg/s^2,
  and the camera bearing within 20 deg of where odometry says the HIVE should be. That last
  check catches a flipped heading sign or a wrong start pose.
- Manual shots (Square, driver 2 R1): the wrong-way guard above. Telemetry shows
  `>>> MANUAL SHOT BLOCKED: WRONG WAY ...`.

**M5 Per-shot log** (`scoring/ShotAttemptLog.java`). About 10 rows a second while a shot is held,
plus one row on every release and one `CALL` row for each made/missed call from driver 2.
Columns: time, mode, speeds, acceleration, turn rate, heading, distance, virtual distance,
flight time, lead, turret angle, HIVE bearing (camera and odometry), aim error, target source and
age, rpm and target rpm, planner and gate verdicts with reasons, fired, outcome. Saved in the
background every 5 s when no shot is being tried, and at stop. Pull it with:

    adb pull /sdcard/FIRST/settings/biobuzz_shotlog_attempts_<number>.csv

(the newest number is the latest run; the file name starts with `biobuzz_shotlog_`, so the
competition lock does not block it).

## Last qualifier's near wrong-way shot

What the code shows, not confirmed on the robot:
- The Dec 6 code that ran (branch `competition-dec6-as-run`) kept the turret locked straight,
  so a shot went wherever the chassis faced. D-pad up tracking used **any** HIVE's tags when no
  alliance was picked, and driver 2's manual stick had a flip option. Any of those, or the robot
  simply facing away, explains it. A turret zero problem does not, since it was centered at INIT.
- Phase 3 aims from the camera only at our own alliance's tags, so a wrong start pose does not
  aim the turret wrong; it only affects memory, search direction and the odometry cross-check.
- The alliance pick lasts until the robot app restarts. INIT now shows `>>> ALLIANCE CHECK` when
  the pick is over 10 minutes old, and a direction-check line: turn the robot LEFT by hand and the
  heading and turret numbers should both go UP.

## Robot test order (after Saturday)

Stop at the first step that fails. Keep moving shots OFF until step 6.
1. **Dry run, no balls.** Match TeleOp with moving shots OFF. Check stationary aim and the
   attempt log file appears and pulls with adb.
2. **Direction check at INIT.** Turn the robot left by hand: heading and turret numbers go up.
   Pick the alliance fresh; confirm no `ALLIANCE CHECK` warning.
3. **Wrong-way guard.** No balls. Face the HIVE, then turn the turret over 30 deg away by hand
   control and press manual shoot: telemetry shows MANUAL SHOT BLOCKED and the feeder does not
   move. Point back at the HIVE: manual shoot works.
4. **Flight times.** Stationary shots at 3-5 distances across the shot map, filmed in slow
   motion from the side. Enter each in Setup 9 page 1.
5. **Feedforward.** Moving shots still OFF. Spin the robot slowly with the HIVE in view: the
   turret should hold on the HIVE.
6. **Single-axis moving shots.** Turn moving shots ON with the top speed at 5 in/s. Strafe only,
   then drive toward/away only, at a steady speed. Pull the log after each set; raise the speed
   by 5 in/s only when most shots score.
7. **Accel gate.** Start and stop sharply while holding shoot: the log should show `gate_ok`
   false with "not steady" and no release.
8. **Combined.** Only after 6 passes: diagonal and drive-while-turning at low speed, then set
   "validated" on Setup 9 page 2.
