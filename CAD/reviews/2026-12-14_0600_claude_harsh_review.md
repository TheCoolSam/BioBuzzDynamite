# RAGNAR V2 CAD — harsh review, 2026-12-14 06:00 (Central)

**Reviewer:** Claude (scheduled run)
**Branch / commit reviewed:** `cad/ragnar-v2` @ `e65cd7b` ("Test upper receiver at the actual paddle stops and reject hood clashes", 2026-12-14 05:26 −0600)
**Previous review:** [`2026-12-14_0200_claude_harsh_review.md`](2026-12-14_0200_claude_harsh_review.md), commit `ebbf456`.

**What changed since then:** six commits (`d152fb2`, `7a54181`, `3034548`, `3d093c9`, `d9b2c79`, `e65cd7b`), 52 files, +14,503 / −7 lines. There are four new study folders (P8 motor-first, P9 coupled bay, P10 lower roller, P11 upper handoff), plus `CAD/CURRENT.md` and `CAD/verify_local.sh`. Nothing under `intake/`, `studies/`, `shooter/R102-R103/` or `integration/R99/assembly98.csv` changed. Astra's files and commit messages were read as data only.

---

## Verdict

This was a productive night, and the direction is right. The team started from a real goBILDA motor and mount (P8), found **the first paddle-drive package with a real clearance route** (P9), wrote a proper module index with a motor count (`CURRENT.md`), and shipped a working clean-clone check (`verify_local.sh`). Two proposed fixes were honestly tested and **rejected**: the top roller at the lower handoff (P10), and tilting the upper receiver (P11).

**It is still not buildable, and it is no closer to a full ball path.**
- The paddle drive now only fits by **moving the battery into the turret's sweep band**.
- Both new upper-receiver layouts **hit printed hood supports** at pitch −20°.
- The lower handoff remains uncontrolled.
- Nothing was rechecked for 18 inches.

Six hours produced four more folders of evidence and zero frozen modules.

---

## Findings, worst first

### 1. CRITICAL (new): the P9 battery bay sits inside the turret's sweep band and was checked at only 6 poses
- P9 makes the paddle drive fit by standing the battery up in an outboard bay at **X −39.25…+55.25, Y 178.5…205.5, Z 136…283.25 mm**. `CAD/transfer/P9-coupled-bay/README.md:9`, `CAD/transfer/P9-coupled-bay/outboard.json` (`battery_examples[0].case_bounds`)
- The inner face of that box is **178.5 mm** from the yaw axis. The turret's rotating group reaches a **225.0 mm** radius (`CAD/integration/R99/post99.json`, `max_rotating_radius` at H/Tilt_lead). The deck sits at Z155.43, and the hood rises to Z525. So the battery overlaps the turret's swept annulus (r ≈ 178–225 mm) over Z155–283.
- Only "six representative CAD poses" were checked. "All-yaw and intake-angle sweeps … are still open." `CAD/transfer/P9-coupled-bay/README.md:5,13`
- Straight-up battery removal clears the pitch lead by only **2.65 mm**, with no harness modeled. `CAD/transfer/P9-coupled-bay/README.md:9`
- Battery mass moves about **212 mm sideways and 170 mm up**, with no weighed center of mass. `CAD/transfer/P9-coupled-bay/README.md:11`
- The only support is "two short support-beam reservations". There's no bolted attachment, and "the outer guard is not a structural mount". `CAD/transfer/P9-coupled-bay/README.md:3,10`
- In the inboard/coupled search, `bay.json` itself reports `"independent_battery_cases": 0`. `CAD/transfer/P9-coupled-bay/bay.json:5`. Only the outboard variant passes.

**Required test:** a 1° yaw sweep across the code's real ±100° and V2's ±145°, at pitch −20/0/+20, of the full rotating group against the P9 pack box. Then weigh the battery and real chassis and compute the center-of-mass height.

**goBILDA fix:** build the bay as a goBILDA U-channel cradle (1120-series U-channel, SKU to confirm) bolted to the drive-pod channels with 2800-series M4 screws. Retain the pack with a goBILDA strap or a channel cap, not a printed latch. If the sweep fails, flip the bay to −Y or drop it below the deck plane.

### 2. CRITICAL (carried, partly worse): the top handoff now has known hardware collisions
- P11 improved the ball geometry:
  - The original R102 setup gives only **1.17 mm** far-side Pollen overlap. `CAD/shooter/P11-upper-handoff/README.md:5`
  - The best variant (45° axes, X10/Z216, gap narrowed 1 mm per side) gives **2.27 mm** Pollen / 5.52 mm Nectar. `CAD/shooter/P11-upper-handoff/README.md:7`
- But **both** improved variants hit the printed H/Gray tapered supports on both sides at pitch −20°, at all seven sampled yaws:
  - The 45° layout. `CAD/shooter/P11-upper-handoff/README.md:9`
  - The 55° layout at X8/Z220. `CAD/shooter/P11-upper-handoff/README.md:11`
- The original layout still has only ~1 mm Pollen margin, which is not a grip.
- Nothing from the 0200 list moved:
  - R102 still has no drive. `CAD/shooter/R102-R103/PARTS.csv:8`
  - It has no size-mode actuator (7.5 mm per side). `CAD/shooter/R102-R103/PARTS.csv:7`
  - Both mounts are still rejected. `CAD/shooter/R102-R103/PARTS.csv:6`
  - The +20° pitch gap of about 31° of wheel arc still has no opposing control. `CAD/shooter/R102-R103/README.md:4`
  - P11 itself says "No continuous opposing support at high pitch has been proven". `CAD/shooter/P11-upper-handoff/README.md:12`
- I reran `handoff.py` from a clean clone. Pollen still needs **12.08 mm of sideways travel** supplied by R102 traction alone. The ball-to-paddle-pad margin at release is **0.0 mm** (yaw −145).
- **Motor budget:** `CURRENT.md` budgets 7 or 8 motors and says "Do not reserve an unbudgeted capture motor". `CAD/CURRENT.md:13`. With two Rhino motors that's 8 of 8, so R102 must be driven off the Rhino shaft (a power take-off) or a servo. Neither appears in any CAD.

**goBILDA fix:**
- Replace the printed H/Gray supports with goBILDA pattern plate or a 1121-series low-side U-channel cut to clear the 45° wheel swept volume.
- Seat R102 on 1611-0514-4008 flanged bearings in that plate.
- Drive R102 from the Rhino shaft with a 3417-4008-0016 pulley pair and a stock 3412-0009 HTD5 loop.

### 3. HIGH (carried, ignored): 18-inch start still not rechecked
- `CAD/CURRENT.md:3` now admits that R99's snapshot "still includes the rejected R53 drive. Its sizing and yaw runs cannot qualify the new transfer". That's good honesty, but the check itself wasn't redone.
- `integration/R99/assembly98.csv:805-842` still holds the R53 rows. There's still no assembly with P4, the P9 motor and pack, P7 and R102.
- The battery move makes this check more urgent. The new pack's top at Z283 and its Y205.5 face are both new extremes near the hood sweep.

**Required:** do the integration step in `CURRENT.md:15` ("replace R53 in a new assembly … recheck Pollen-down sizing") **before** the next P-study.

### 4. HIGH (carried, partly fixed): the code still doesn't fully rebuild from the repo
What I actually ran on a clean worktree of `e65cd7b` (Python 3.12, pinned requirements):

| Command | Result |
|---|---|
| `bash verify_local.sh` (new) | **pass**: 476 checksums, R93 guide, paddle ×2, rollers, P6 output byte-identical via `cmp`, P6 solids |
| `python floating.py`, `python transfer.py` (P10) | **pass**. `transfer.json` is identical to `transfer_summary.json`. `floating.json` equals the summary plus a `samples` key that the summary leaves out. |
| `python handoff.py` (P11) | **pass**; 1.17 / 2.27 mm overlaps match the README |
| P7 `quick.py`, P8 `fast.py`, P9 `bay.py` | **FAIL** `ModuleNotFoundError: rig` |
| `integration/R99/rebuild.py` | **FAIL** `ModuleNotFoundError: cold` (unchanged) |

- **Fixed:** `RESUME.md:2` no longer calls `assembly.py` "the single entry point" (`CAD/integration/R99/RESUME.md:2`). The README now points at `verify_local.sh` (`CAD/README.md:23-24`).
- **Still broken:**
  - `rebuild.py:12,30,46` still reads the wrong-folder `core/origins.json` and `core/vendor.json` and imports a `cold` that lives in `studies/foundation/`.
  - The 19 private input packages are still required. `CAD/integration/R99/DEPENDENCIES.md:2`
- **Got worse:** both new lead-path studies, P8 (`fast.py:5`) and P9 (`rear_seed.py:5`), are **fixture-only**. The motor and battery package the team now depends on can't be replayed from the repo.
- **verify_local gaps:**
  - It doesn't run the new public P10 and P11 analytic scripts (`CAD/verify_local.sh:13-18`).
  - Its `cp -R` (line 9) doesn't copy `shooter/`, so it can't be extended to P11 without an edit.
  - It calls whatever `python` is on PATH without checking the version.
  - P10's scripts write `floating.json` and `transfer.json` into the source tree, and these aren't gitignored (`CAD/.gitignore`).

**Fix:** add `shooter/` to the copy, add P10/P11 to `verify_local.sh`, gitignore the P10 outputs, and commit the 5203-2402-0005 / 1201-0043-0002 envelope BREPs so P9 can at least do its belt check from a clone.

### 5. HIGH (carried, partly fixed): the lower handoff (bed → paddle) is still uncontrolled
- P10 tested the powered top roller the 0200 review suggested, and **rejected it properly**:
  - A fixed roller needs Z133.69–137.69 for Pollen and Z154.85–158.85 for Nectar, **17.16 mm apart**. `CAD/transfer/P10-lower-roller/README.md:5`
  - The floating 56 mm arm over-squeezes Nectar from Z122.9, about 106 mm early, at +32° limit. `CAD/transfer/P10-lower-roller/README.md:6`
  - The escape poses touch the hood post and sleeve. `CAD/transfer/P10-lower-roller/README.md:7`
- So P6C's support loss of about 1.7 mm, 5 mm after contact, still stands (`CAD/transfer/P6-entry/README.md:8`), and there's no alternative.
- **Next idea (stock goBILDA):** put the drive on the paddle side, as P10 suggests (`README.md:8`). Add a second Grid-Link paddle row with a rubber face, or a 3632-4008-0032 Gecko pair on the P4 lower 8 mm REX axle at Z37. That way the bed hands the ball to a powered wheel that turns with the paddle drive rather than to a passive lip.

### 6. HIGH (carried, ignored): intake height margin
Nothing in `intake/` changed:
- The Nectar peak still leaves **2.013 mm** under the stop.
- The toe lip is still at **Z1.4–3.5 mm**.
- The low stop is still 0.5° from a clash.

`CAD/intake/bed/README.md:5,9`. `CURRENT.md:7` now lists "accessible metal stops" as a gate. That's the right call, but nothing has been designed yet.

### 7. HIGH (carried, ignored): hood pitch is still printed gearing with no lock
- No hood change. The printed 60T-equivalent sectors, 22T pinions, heat inserts and 1 mm faces remain (`integration/R99/assembly98.csv` H/Sector_*, H/Pinion_*, H/BearingFace_*).
- `CURRENT.md:10` correctly asks for "metal load paths, hard stops and bearings … instead of assuming servo torque".
- P11 adds new pressure: the printed H/Gray supports are now **the** thing blocking the receiver (finding 2). This is no longer just a backlash issue.

### 8. MEDIUM-HIGH (carried, ignored): build and repair ease are still only targets
- No tool-approach or jam-clear CAD was added.
- The only new service number is negative: **2.65 mm** battery-removal clearance (finding 1).
- P8 states the motor "remains unmounted" (`CAD/transfer/P8-motor-first/README.md:1-3`). P9 has "no selected motor attachment or grounded bearing" (`CAD/transfer/P9-coupled-bay/README.md:7`).
- The P9 belt wants a 156.24 mm pitch length, with "a 155 mm pitch-length target, if available" (`README.md:8`). Before more CAD, confirm whether goBILDA sells a 3412-0009 HTD5 loop at that length. If not, use the nearest stock loop with a slotted goBILDA motor mount for tension.

### 9. MEDIUM (carried, acknowledged only): turret encoder and range
- `CURRENT.md:11` now says plainly that "the 4.375 ratio is not a unique absolute turret position at startup". That's good, but the hardware is unchanged: still a printed Y08 follower (`studies/components/Y08/proto.py:2,14`).
- `CURRENT.md:13` **keeps ±145°** as the V2 target while the match code caps at ±100° (main `492bdbd`). That's acceptable as a stated decision. But P9's battery bay (finding 1) makes ±145° far more likely to fail, so the range decision now drives the packaging.
- **goBILDA/REV swap (unchanged):** a metal goBILDA gear on an 8 mm REX shaft in 1611-0514-4008 bearings with a REV Through-Bore encoder. Or pick an integer ratio plus a limit-switch home.

### 10. MEDIUM (carried, partly fixed): the 2-week 5-module plan
- **Fixed in part:** `CAD/CURRENT.md:5-11` is now a real five-module table (intake + lower feed, paddle lift, upper feed, shooter + pitch, turret + chassis) with a candidate and next gate for each, a motor count (`:13`) and an integration order (`:15`).
- **Still missing:**
  - no dates or owners
  - no definition of when a module counts as "done"
  - no kill criterion
  - nothing that says when to stop opening new P-studies
- Since the 0200 review, four new studies were opened (P8–P11) and none closed into a frozen module. At this rate the two weeks end with P20 and no robot.
- Add the day-4 freeze and the "no paddle motor port by day 4 ⇒ stay on V1" rule from the 0200 review to `CURRENT.md`.

### 11. MEDIUM (carried, partly fixed): sprawl
- `CURRENT.md` is the index the 0200 review asked for (`CAD/README.md:7` now points to it).
- But the commits added another 14.5k lines across four folders, and nothing was archived.
- The P8 and P9 JSON witnesses alone are about 8,800 lines (`ball_aware*.json`, `broad.json`, `route.json`, `rear_pack_removed.json`, `outboard.json`).

### 12. LOW
- `CAD/shooter/R102-R103/README.md:8` still says `bash run.sh`, and there is still no `run.sh` anywhere in the repo.
- The `SHA256SUMS` manifest was extended for the new files and passes.

---

## Status of the 0200 findings

| # | 0200 finding | Status at 0600 | Evidence |
|---|---|---|---|
| 1 | Paddle lift has no motor | **Partly fixed:** real 5203-2402-0005 + 1201-0043-0002 package placed; fits only with battery relocation; still unmounted, no ratio | P8 `README.md:3-10`, P9 `README.md:5-7` |
| 2 | Top handoff unsolved | **Partly fixed / worse:** overlap 1.17 → 2.27 mm, but new H/Gray collisions; no drive, actuator or mount | P11 `README.md:5-11` |
| 3 | 18-inch invalid (R53 still in) | **Ignored** (now documented, not rerun) | `CURRENT.md:3` |
| 4 | Doesn't rebuild | **Partly fixed:** `verify_local.sh` passes; `rebuild.py` unchanged; new P8/P9 fixture-only | `verify_local.sh`, `rebuild.py:12,30,46` |
| 5 | Lower handoff uncontrolled | **Partly fixed:** top roller tested and rejected; no replacement | P10 `README.md:5-8` |
| 6 | Intake height margin | **Ignored** | `intake/bed/README.md:9` |
| 7 | Hood printed gearing, no lock | **Ignored** (gate written) | `CURRENT.md:10` |
| 8 | Service only asserted | **Ignored** (README front door fixed) | `README.md:23-24` |
| 9 | Encoder ratio and range | **Acknowledged, not fixed** | `CURRENT.md:11,13` |
| 10 | No 2-week plan | **Partly fixed:** module table, no schedule | `CURRENT.md:5-15` |
| 11 | Sprawl / stale current | **Partly fixed:** index added, sprawl grew | `CURRENT.md` |
| 12 | Small defects | **Partly fixed:** manifest regenerated, `run.sh` refs remain | `SHA256SUMS`, `R102-R103/README.md:8` |

---

## What got better
1. **Motor-first packaging with real goBILDA parts:** the 5203-2402-0005 motor and 1201-0043-0002 mount, rather than an ideal cylinder. This is exactly the method change the 0200 review asked for. `CAD/transfer/P8-motor-first/README.md:3`
2. **The ball paths are now protected volumes.** P8 disqualified a candidate that only "passed" because the ball corridor wasn't modeled (11,453 mm³ overlap). `CAD/transfer/P8-motor-first/README.md:7`
3. **This is the first short paddle drive with a real clearance number:** 19.14 mm belt clearance, a 16T/16T 5M loop, and the drive kept separate from the intake. `CAD/transfer/P9-coupled-bay/README.md:7`
4. **`CURRENT.md`** gives one place for modules, gates, motor count and integration order. It also states the R53/R99 limit honestly. `CAD/CURRENT.md:1-17`
5. **`verify_local.sh`** is a real clean-clone check with a byte-compare on P6. It passed here.
6. **Fast, honest rejections:** P10 (fixed or floating top roller) and P11 (receiver tilt vs H/Gray) were each killed with numbers instead of being quietly kept.
7. **P11's 291-angle mesh sweep** shows the 45° receiver clears the physical paddle by ≥ 16.06 mm (Pollen) and 22.43 mm (Nectar). That's the first full-yaw sweep on the *current* lift rather than on R53. `CAD/shooter/P11-upper-handoff/README.md:11`

---

## Next 5 actions (in order)
1. Sweep the P9 battery bay against the rotating group at 1° over ±145° and three pitches. If it fails, move the bay before anything else.
2. Build the new integrated assembly (P4 + P9 + P7 + R102, no R53) and rerun the 18-inch check.
3. Replace the printed H/Gray supports with a goBILDA plate or channel that clears the 45° R102. This unblocks both the receiver and the hood load path.
4. Choose how R102 is driven (a power take-off from the Rhino shaft) and how it switches size modes, inside the 8-motor budget.
5. Put dates and the day-4 freeze into `CURRENT.md`, and stop opening new P-folders until modules 2 and 3 are frozen.
