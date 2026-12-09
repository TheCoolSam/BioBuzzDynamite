# Worlds code ideas: what was built (Dec 8, 2026)

Built on top of Phase 3 (branch `claude/project-thread-9xt3cw`). The ranked list and the reasons are in the
"Ragnar BioBuzz code: ranked ideas for Worlds" doc. Phase 3 already covered single-tag HIVE normals, the loop
profiler, the match log and replay, Setup 8 shot trials, and the "how to recover" hints, so those were not rebuilt.

**Nothing here has run on Ragnar.** Everything new is either advice on the driver station or OFF until the team
turns it on after testing.

| # | What | Where | Default |
|---|------|-------|---------|
| W01 | Match clock: rumble at 60 s left (G410 NECTAR window) and 15 s left (go park), "1:23 left" line | `match/MatchClock`, BIOBUZZ Match | ON (advice only) |
| W02 | Tip estimate: our releases since the last tip the camera saw, POLLEN still needed if the CELL was empty | `scoring/TipCounter`, BIOBUZZ Match | ON (telemetry only) |
| W03 | Fixed-spot preload: fire the preload from a measured spot with the turret centred, no camera lock needed | `auto/FixedSpotShot`, BIOBUZZ Simple Auto | OFF |
| W04 | Burst cadence: next same-type ball feeds once the wheel is back within a wider band, no settle wait | `scoring/ScoringSequencer`, Setup 7 | OFF |
| T01 | Run every test suite without Gradle | `tools/run-desktop-tests.sh` | - |

## W01 match clock

- Counts the 2:00 TeleOp from START. If START is pressed late, every cue is late by the same amount.
- Driver 2 always feels the cues; driver 1 only with rumble on in the driver prefs.
- ENDGAME = 2 blips, PARK = 3 blips. The park time (15 s) is a guess: time the drive from a usual shooting spot to
  the PARK spot and change `MatchClock.Config.parkWarnSec` if it needs more.

## W02 tip estimate

- An empty CELL tips at 8 POLLEN (7 does not); 3 NECTAR + 3 POLLEN also tips, so a NECTAR counts as 5/3 POLLEN.
- It counts our releases with release evidence. A release is not a score: misses count, partner shots do not.
- When the camera freshly sees the other CELL up, it calls that a tip and starts again from empty. If the new up
  CELL is not empty after a tip, the number is low; read it as a rough guide.

## W03 fixed-spot preload (Simple Auto)

Why: today the preload only fires with a camera lock. If the Limelight misses the tags early, the 20-point tip
from the preload is gone. Fixed-turret teams shoot from a measured spot instead.

How it works when turned on:
1. Dashboard "Simple Auto": `FIXED_SPOT_SHOT` on, `FIXED_SPOT_CELL` = 1 (FAR) or 2 (AUDIENCE) for the CELL the
   spot was measured for. Options saves.
2. INIT, every match: **L2** cycles "which CELL is UP now" (NOT_SET, FAR, AUDIENCE). It is never saved.
3. Only if that matches `FIXED_SPOT_CELL`: the turret holds its centre for the whole preload (no chassis turn), and
   the preload fires when Pinpoint says the robot is within `FIXED_SPOT_POSITION_TOL_IN` (2 in) of the shot spot
   (`SHOT_MOVE_FORWARD_IN` / `SHOT_MOVE_STRAFE_IN`) and `FIXED_SPOT_HEADING_TOL_DEG` (2 deg) of the start heading,
   and the turret is within 1.5 deg of centre.
4. The camera can still stop it: a fresh frame showing the other CELL up, or saying the centred turret is off the
   CELL by more than the aim tolerance, holds the shot.
5. Anything else (not set, other CELL up, timed legs with no Pinpoint, later shots): the normal vision shot.
6. Shot speed and hood are the saved ones (`SHOT_RPM` / `HOOD` from the bench file), as before.

Burst (W04) also applies to auto shots once it is on.

## W04 burst cadence

- Phase 3 feeds one ball and waits for the wheel to be within 4 % for 0.15 s. With burst on, the NEXT ball of the
  SAME type within 1 s of a release may feed once the wheel is within the burst band (6, 8 or 10 %), with no settle.
- Still one ball per feed. Possession, identity, compression set for this ball, hood, aim, jam and e-stop are all
  checked as before. Mixed types and manual shots never burst. Telemetry shows `BURST` on such a feed.
- Turn on in **Setup 7: Create + L1** (OFF, 6 %, 8 %, 10 %), then Options to save. Out-of-range values read as OFF.
- In the desktop model (10 % speed loss per ball, 0.35 s recovery) 3 balls took 1.0 s instead of 1.7 s at 8 %.
  The real gain and whether the slower balls still go in are unknown until Setup 8 trials.

## Robot tests before using any of it

1. W01: run BIOBUZZ Match for 2:00 with a stopwatch; both cues on time, both gamepads buzz.
2. W02: shoot 8 POLLEN into an empty CELL on a practice HIVE; the estimate reaches 0 near the tip and restarts
   when the camera sees the other CELL up.
3. W03: measure the shot spot for each CELL on a real field. 10 runs with the Limelight unplugged: the preload goes
   in from the spot. 5 runs with the wrong CELL set in INIT: it must fall back to vision and never fire blind.
   5 runs pushed 3 in off the spot: it must hold.
4. W04: Setup 8 trials at the burst band (for example 20 balls in bursts of 3) against 20 normal; turn it on only
   if the burst balls score as often.

## Not built (needs the robot or hardware)

- Two-tip auto: needs Pedro tuned and a measured pickup path.
- Intake 4-piece guard (G407): needs a sensor or a measured count at the intake.
- Shooting while moving stays behind the Phase 3 validation gates.

## Running the tests here

`tools/run-desktop-tests.sh <deps-dir>` compiles all of TeamCode (OpModes too) with javac and runs every
`test/*Scenarios` suite. Dec 8: 36 suites pass (WorldsScenarios added, 52 checks).
