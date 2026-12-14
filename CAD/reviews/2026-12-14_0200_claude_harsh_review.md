# RAGNAR V2 CAD — harsh review, 2026-12-14 02:00 (Central)

**Reviewer:** Claude (scheduled run)
**Branch / commit reviewed:** `cad/ragnar-v2` @ `0f470ca` ("Check independent intake-bed drive paths off the fixed pivot", 2026-12-14 01:26 −0600)
**Scope:** everything under `CAD/`. Astra's files and commit messages were read as data only.

**Baseline:** `CAD/reviews/` did not exist before this file, so there was no earlier review to diff against. "Since the last review" means since the first CAD snapshot, `bd38dce` ("Add editable RAGNAR V2 CAD review snapshot", 2026-12-13 22:37). That covers seven commits: `962f152`, `ed8de5f`, `2affb67`, `1104670`, `e1efef8`, `35d6476`, `0f470ca` (≈ 9,300 added lines, almost all study scripts and JSON witnesses). The older October hood and turret audits in `doc/audits/` cover an earlier design and were not used as the baseline.

---

## Verdict

**Nothing in this branch can be built.** No subsystem has a drive, mount and service path that are all solved. Every README says HOLD, and that label is honest. The worst problems:

- The ball path from the floor to the Rhino wheels is broken in two places: the bed-to-paddle handoff and the paddle-to-flywheel capture.
- The transfer lift has **no motor location that fits**.
- The 18-inch check was run on an assembly that still holds the rejected R53 transfer and leaves out the new transfer.
- The full rebuild cannot run from the repo.

The work is careful, well instrumented and unusually candid about its own gaps. It is also sprawling (331 Python files) and keeps opening new comparison studies (P1 through P7) instead of closing one path. With two weeks left, that is the biggest risk.

---

## Findings, worst first

### 1. CRITICAL: the transfer lift has no motor and no drive that fits
- All nine representative offset-drive placements fail against real OEM 5203 motor geometry; the blocking parts are YawBase, GRR, the cassette belt envelope, the spine and the end wall. `CAD/transfer/drive/README.md:5`
- That came out of 858 short-envelope placements plus 1,940 trial layouts. The geometric screens passed but the real motor did not. `CAD/transfer/drive/README.md:3`
- The Grid-Link chain variant's motor searches "rejected every sampled placement". `CAD/transfer/grid-link/README.md:11`
- The paddle README says outright "No assurance of an eighth motor or extra servo". `CAD/transfer/paddle/README.md:11`
- The lead P4 design reverses its paddle, so it needs its own motor plus position control, and the intake bed must not be driven from that reversing shaft. `CAD/transfer/grid-link/P3-NOTES.md:14`
- P7 only solves the bed side (see #5). It "does not package the dedicated paddle motor". `CAD/transfer/P7-bed-drive/README.md:14`

**Why it's worst:** a lift with no motor isn't a mechanism. Everything else in the transfer is downstream of this.

**Required test:** before any other transfer CAD, fix the motor count on paper (drive 4 + intake 1 + flywheel(s) + paddle = ?, against the FTC 8-motor limit). Then place a **real** goBILDA 5203 motor STEP plus a goBILDA pillow-block or channel mount first, and route the drive to it, not the other way round. Try the motor vertical, outboard of the battery strap and above the drive pods, driving the lower 10T REX sprocket through a goBILDA 3417 16T pulley stage. Stop running envelope searches that start from the cassette.

### 2. CRITICAL: the top handoff (paddle → Rhinos) is unsolved at every turret angle
- On the yaw axis, Pollen misses actual Rhino contact by **6.44 mm** even at Z248, and needs **11.63 mm** more +X at Z219. `CAD/transfer/paddle/README.md:9`
- The proposed fix is the R102 yaw-following 32 mm Gecko pair (3632-4008-0032) at X10/Z217 with a 55° traction axis. It has:
  - no drive ("drive and cable, unmodeled") `CAD/shooter/R102-R103/PARTS.csv:8`
  - an unmodeled **7.5 mm per-side size actuation** between Pollen and Nectar `CAD/shooter/R102-R103/PARTS.csv:7`, `CAD/shooter/R102-R103/README.md:2`. Springs and tubing are banned (`CAD/README.md:25`), so this needs another actuator.
  - **both** bearing-bridge mounts rejected for overlapping foot posts, OEM feet and the tower/spine. `CAD/shooter/R102-R103/README.md:6`, `CAD/shooter/R102-R103/PARTS.csv:6`
- **Pitch +20°:** there is no opposing control from about −16° to +15/+16° of wheel arc, roughly 31° in which the ball is held by nothing. Trimming the outlet does not fix this. `CAD/shooter/R102-R103/README.md:4`
- **Pitch −20°:** the ball route collided with H/Outlet. The R103 relief leaves **0.95 mm** Pollen margin to a 6 mm part that is printed or unselected (`CAD/integration/R99/PARTS.csv:16`). `CAD/shooter/R102-R103/README.md:4`
- **Handoff height:** P4's last supported Pollen center is Z218.06, and R102 assumes capture starts at Z214. That is ~4 mm of overlap on a rigid-ball estimate. The 44-link chain option already loses margin. `CAD/transfer/grid-link/linear_candidate.py:25`, `CAD/transfer/grid-link/P3-NOTES.md:9`
- **The direct alternative (P5)** fails both ways. A 120 mm Rhino hits the pitch gear hubs with 0.71 mm overlap. Moving the 96 mm pair to X74 means redesigning the bearing seats, compression and stops together. `CAD/shooter/P5-direct/README.md:3-5`

**Turret-angle coverage:**
- R99 swept the yaw at 1° from −145° to +145°, but the nearest pair it reports (4.024 mm) is against the **rejected R53 belt envelope**, not the paddle cassette. `CAD/integration/R99/RESUME.md:3`, `CAD/integration/R99/assembly98.csv:805-842`
- The paddle cassette itself was checked at only 7 yaw angles (0/±45/±90/±145). `CAD/transfer/paddle/README.md:7`
- R102 was checked at 7 yaw × 3 pitch. `CAD/shooter/R102-R103/README.md:4`
- Turnover vs receiver was checked at 59 poses in 5° steps, and all three rolling loops clash. `CAD/transfer/grid-link/P3-NOTES.md:13`
- **The match code caps the turret at ±100°** (commit `492bdbd` on main, "battery on the turret"). Meanwhile the CAD spends its sweep budget on ±145° and samples the ±100° band only coarsely.

**Required test:** a 1° sweep from −100° to +100° (the code's real cap) with pitch at −20, 0 and +20, for P4 paddle + R102 + R103, both ball sizes. Then a bench rig: a goBILDA channel stand, one 5203 on the paddle chain, the R102 pair on goBILDA 1611-0514-4008 flanged bearings, and real Pollen and Nectar fed 50× each.

### 3. HIGH: the 18-inch start check is not valid for the current design
- The only full Pollen-down start number is 448.886 × 434.360 × 422.855 mm, leaving **8.31 mm** of X spare. `CAD/integration/R99/post99.json` (`nominal_start_mesh`), `CAD/integration/R99/RESUME.md:6`
- That 841-part scene **still contains the rejected R53 transfer**: stator rows F/… and receiver rows R/… (`CAD/integration/R99/assembly98.csv:805-842`). Its own checkpoint says "Do not build the R53 belt pair". `CAD/integration/R99/RESUME.md:5`
- It leaves out the paddle cassette and its motor, the P7 belt, R102 supports and drive, the size actuator and real wiring. Every subsystem README repeats "18-inch start has not been rechecked": `CAD/shooter/R102-R103/README.md:6`, `CAD/transfer/paddle/README.md:11`, `CAD/transfer/common/README.md:11`.
- The X limit parts are intake parts (P/RStem, P/Gecko-3, K/FL_wheel). The start depends on the intake being held at −34.63° (`physical_settings_mm_or_deg.arm` in post99.json). Nothing here shows what holds the intake at that angle, or the turret at yaw 0, during the start inspection.
- `limits99.py:26` measures each axis as `max − min(min, 0)`. That's fine for Z from the floor, but X and Y depend on the frame origin staying inside the robot. Add an assert.

**Required test:** remove the F/ and R/ rows and add the P4 cassette, a real 5203 motor, the P7 loop, R102 and wiring. Rerun the size check with a +3 mm tolerance band. Then measure the real robot in a sizing box, because 8.3 mm is less than typical build error on a 450 mm frame.

### 4. HIGH: the code does not rebuild from the repo
What I actually ran, on a clean worktree of `0f470ca` with Python 3.12 and the pinned `integration/R99/requirements.txt`:

| Command | Result |
|---|---|
| `sha256sum -c SHA256SUMS` | **pass**, all 427 entries |
| `python replay_guide.py` | **pass**: R93 28 mm stroke overlap `[0,0,0]`, both BREPs read back |
| `python transfer/paddle/paddle_geometry.py` (centered and `PADDLE_FORWARD=1`) | **pass**, 22 solids each |
| `python transfer/rollers/envelope.py` | **pass**; 40.077 and 75.089 mm straddles match `analytic.json` |
| `python transfer/P6-entry/paddle_entry.py`, `entry_solids.py` | **pass**; output identical to the committed JSON, 2.443 mm clearance |
| `python transfer/P7-bed-drive/quick.py`, `shortlist_boxes.py` | **FAIL** `ModuleNotFoundError: rig` (`bed_drive.py:4`) |
| `python -B integration/R99/assembly.py` (any `--task`, `--base core`) | **FAIL** "Supply --base or run rebuild.py": `core/` has no `stand/P.json` |
| `python -B integration/R99/rebuild.py --inputs …` | **FAIL** `ModuleNotFoundError: cold` (`rebuild.py:30`) |

Concrete defects:
- `rebuild.py:8,12` reads `core/origins.json`, but the file is at `integration/R99/origins.json`.
- `rebuild.py:46` reads `core/vendor.json`, but it is at `integration/R99/vendor.json`.
- `rebuild.py:30` imports `cold`, but `cold.py` only exists at `studies/foundation/cold.py`.
- The rebuild needs **19 private "Library" packages** whose IDs are redacted (`integration/R99/DEPENDENCIES.md:2`, `integration/R99/rebuild.py:13`), so nobody outside the original workstation can run it.
- `assembly.py:14` and 57 other `.py` files hard-code `/opt/ragnar-workbench/...`. Example: `studies/upper/guide_mount/saddle93.py:5`.
- 36 files import modules that exist nowhere in the repo, for example `hood97.py:4` (`high96`), `land94.py:9` (`probe94`), `studies/foundation/basecad.py` (`check09`, `vendor`).
- `matplotlib`, `shapely` and `ezdxf` are imported (e.g. `transfer/P6-entry/plot_entry.py`, `studies/lower/stages/belt_d36_cad.py`, `studies/components/K04_pack/profiles.py`) but are not in either requirements file.
- The P4 lead design (`transfer/grid-link/linear_candidate.py:8`) needs `3308-0008-0003.brep`, which is gitignored (`CAD/.gitignore`). It has to be regenerated from a goBILDA download by `datum.py`.
- `linear_candidate.py:7` builds its paddle by `exec`-ing a **text slice** of `grid_paddle.py`. Any edit to that file silently changes or breaks P4.

**Bottom line:** the README is honest that this is "not a clean-clone full-robot build" (`CAD/README.md:17`). But `integration/R99/RESUME.md:2` still calls `assembly.py` "the single entry point", and from this repo that entry point builds nothing.

**Fix:**
1. Move `cold.py`, `origins.json` and `vendor.json` paths into one place.
2. Commit the small goBILDA BREPs or STEPs (they are vendor-public) under `CAD/vendor/`, with their hashes.
3. Add a `CAD/rebuild_local.sh` that runs every reproducer that should work offline, and fails loudly.

### 5. HIGH: the lower handoff (intake bed → paddle) does not hold the ball
- With P6C (a 15 × 3.5 mm bevel, rear axle raised and shifted), the climb angle drops from 39.5° to 13.1°. But the belt **loses direct support 1.68 mm (Pollen) / 1.61 mm (Nectar) just 5 mm after first paddle contact**, and the README itself says "This is not a controlled handoff". `CAD/transfer/P6-entry/README.md:8`
- Belt-to-paddle clearance is 2.44 mm nominal (it was 1.41 mm). `CAD/transfer/P6-entry/README.md:7`
- The bevel leaves a **1.5 mm printed lip** on a part that strikes balls every cycle. `CAD/transfer/P6-entry/README.md:5`
- The intake bed README says the ball "can lose restraint from the rear pulley to the rising paddle". `CAD/intake/bed/README.md:9`
- P7's rear route wants a 476.021 mm belt; the stock 475 mm loop gives −0.511 mm center change. It has to be solved with a real tensioner. `CAD/transfer/P7-bed-drive/README.md:13`
- P7's clearance pass is a **bounding-box screen**, not a solid check. `CAD/transfer/P7-bed-drive/README.md:11`
- **Fix:** put a goBILDA 3632-4008-0048 Gecko (or the same 32 mm Gecko used in R102) on an 8 mm REX shaft as a powered top roller over the bed's rear end, driven from the same P7 belt. Stop shaping the paddle lip to compensate.

### 6. HIGH: intake height has about 2 mm of margin and a scraping toe
- The Nectar route peak is Z133.987, leaving **2.013 mm nominal spare** under the hard stop. Grip-geometry reserve is +1.79 mm Nectar, +1.71 mm Pollen. `CAD/intake/bed/README.md:9`
- The flat Z27 bed *hits* the upper stop. `CAD/intake/bed/README.md:9`
- The toe lip is at Z3.5 and the lower print edge at **Z1.4 mm** off the tile: "risks scraping a raised tile or debris". `CAD/intake/bed/README.md:9`
- The low stop lands at +0.000057 mm mesh gap and clashes if lowered 0.5°. `CAD/intake/bed/README.md:5`
- The stop's screw approaches intersect nearby support hardware. `CAD/intake/bed/README.md:5`
- **Fix:**
  - Raise the toe to ≥ 6 mm and make the lead-in from goBILDA-mounted rollers, not a printed lip.
  - Make the stop adjustable with a goBILDA 1502-series pin in a slotted pattern plate, so ±1° can be tuned on the field instead of reprinted.
  - Rerun the Nectar peak with at least ±1 mm stop tolerance.

### 7. HIGH: hood pitch is printed gearing with no lock
- The pitch drive is two printed "Paired 60T-equivalent moving arc" sectors on heat inserts, driven by "Paired 22T" printed pinions, running on "1 mm flat bearing face, prototype" pads, through a servo lead. `CAD/integration/R99/assembly98.csv` (H/Sector_L/R, H/Pinion_L/R, H/BearingFace_*, H/Hood_lead)
- The carriage cheeks are printed ("Twin carriage cheek", H/Orange_±1), with bronze bushings on plain 6 mm rods held in thermal inserts.
- "There is no tested anti-backdrive lock", and "the main pitching and compression load path still needs bench validation". `CAD/shooter/R102-R103/README.md:6`
- Every shot loads the hood. Printed sector teeth plus heat-insert screws plus backdrive means the pitch will drift during a match.
- **goBILDA swap:**
  - Replace the printed sectors with a goBILDA hub-mount gear, or a cut-down goBILDA steel gear, on an 8 mm REX shaft (pick the SKU from goBILDA's current gear line and confirm stock).
  - Drive it with a goBILDA servo (or the same Axon, 2004-0025-0002, already used on the yaw) through a goBILDA servo hub, at a ratio that holds against shot load.
  - Replace the 1 mm printed bearing faces with 1611-0514-4008 flanged bearings.

### 8. MEDIUM-HIGH: build and repair ease are asserted, not shown
- The service gates ("four accessible M4 fasteners", "jam removal must not require removing the turret, guards, or shooter", "teammate builds it from loose parts") are **goals, not results**. `CAD/transfer/drive/SERVICE-GATES.md:3-7`
- No tool-approach or extraction CAD exists for the paddle cassette.
- The only access check, `intake/bed/service.json`, is a 9 mm straight-driver cylinder "from bounding centers", and those approaches **intersect support hardware**. `CAD/intake/bed/README.md:5`
- The upper keeper/guide uses M4 **locknuts captured in printed 7.30 AF sockets** (`CAD/integration/R99/PARTS.csv:10,13`) on an "8 mm bar surrogate, not an identified … stock part". `CAD/studies/upper/guide_mount/README.md:3`
- The R94 web, deck tab and end stop are custom 3.43 mm 6061 plates (`CAD/integration/R99/PARTS.csv:4-6`). That means machining.
- The saddle93 scene check reports `mesh_min: [10.0, "", …]`, the cap value with no named nearest part. That is not a clearance; it means nothing was found within the cap. `CAD/studies/upper/guide_mount/saddle93.json`
- The top-level README still tells reviewers to start with `saddle93.py` (`CAD/README.md:25`), even though the lead path is now the paddle (`CAD/transfer/REVIEW-STATUS.md:3`). The front door points at an off-path study.
- **Fix:** model one jam-clear in CAD with the shooter installed: a 92 mm Nectar stuck between paddle and R102, with a hand or tool removal path at yaw ±100°. Until then, assume clearing a jam means taking the hood off.

### 9. MEDIUM: turret encoder (CAD and code disagree)
- The Y08 encoder is a **printed** 32T M1.5 follower gear on the 140T ring, with a +0.25 mm center bias and 8 mm travel, printed body, lid, rotor and disc, McMaster 6656K189 bearings and four heat inserts. `CAD/studies/components/Y08/proto.py:2,14-16`, `CAD/integration/R99/core/rig.py:33`, `CAD/integration/R99/assembly98.csv` (Y/Encoder_*)
- The ratio is **140/32 = 4.375**. The match code (main, commit `531e11a`) says "HexBore: about 4" and "one HexBore turn = about 90 deg of turret at 4:1" (`TeamCode/.../CrTurretSetupOpMode.java:234,336`). One of them is wrong. If the code were set to 4.0 instead of measuring 4.375, the angle error would grow 8.6% across the range; at ±100° that's ±8.6°. The code measures the ratio in Setup step 6, so it will probably work out. But the CAD should match the hardware that's actually on the robot.
- 4.375 encoder turns per turret turn means an absolute encoder can't give absolute turret angle across ±100° (2.4 encoder turns). The code must count wraps from a power-on zero. That's fine if it's done deliberately, and dangerous if the turret is bumped while unpowered.
- **CAD vs code range:** the CAD targets ±145°; the code caps at ±100° (`492bdbd`). Pick one and write it into `CAD/transfer/common/README.md`.
- **goBILDA/REV swap:** replace the printed follower and housing with a goBILDA steel or aluminium gear on an 8 mm REX shaft in two 1611-0514-4008 bearings, in a goBILDA channel or pattern-plate bracket. Couple a REV Through-Bore encoder directly. Or use an integer ratio so wraps are predictable.

### 10. MEDIUM: the "2-week 5-module plan" doesn't exist in the repo
A search of the whole branch for "two-week", "2-week", "5-module", "five module", "module plan" and "week 1/week 2" turned up nothing. The only `module` hits are part classes in `assembly98.csv`. There is no schedule, owner list, module boundary or interface document. The closest thing is "What to review next" (`CAD/transfer/REVIEW-STATUS.md:42-44`), which is a wish list.

Given findings 1–7, a 2-week, 5-module build only works if each module is **frozen to a stock-parts bench prototype by day 4**. Here's a plan that could actually be done in that time:

| Module | Days 1–4 (freeze) | Days 5–9 (bench) | Days 10–14 (integrate) |
|---|---|---|---|
| M1 Intake + bed | Keep R98 intake; raise toe; adjustable stop | 50 balls/size from tile into bed | Size-box check with real stop |
| M2 Paddle lift (P4) | **Assign the motor port first.** Real 5203 placed; goBILDA chain + Grid-Link | Reversal at speed, 500 cycles, encoder homing | Swap cassette with shooter on, timed |
| M3 Top capture (R102) | Pick ONE fixed gap; pick the size actuator (servo) or drop Nectar | Both sizes into Rhinos at pitch −20/0/+20 | 1° yaw sweep ±100° in CAD |
| M4 Hood pitch | goBILDA gear + servo hub + bearings, no printed sector | Shot-load drift test, 30 shots | Recheck R103 margin |
| M5 Turret + encoder | Match CAD ratio to the robot; ±100° | Encoder wrap/zero after power cycle | Cable wrap at ±100° |

**Interface rule:** each module owns its mounting holes on the goBILDA 8 mm grid, and no module may change another module's datums. If M2 has no motor port assigned by day 4, **stop V2 and keep improving V1.**

### 11. MEDIUM: the branch is sprawling and the "current" assembly is stale
- 331 `.py` files with versioned names (`fixed50_mount.py`, `fixed50b_mount.py`, `paired51.py`, `paired51b.py`, `u32_mount.py`, `u32b_mount.py`, `meshpath06.py` / `meshpath55.py` …) in `CAD/studies/**`.
- No index says which one is current.
- `assembly98.csv` (the "current" task) still contains the rejected design (finding 3).
- Each new commit adds a new P-number folder rather than replacing the last one.
- **Fix:** add a `CAD/CURRENT.md` that lists the single current file for each module, and move the rest to `CAD/archive/`.

### 12. LOW: smaller defects
- `CAD/integration/R99/RESUME.md:2` says to "unpack in a clean directory and run sha256sum -c". That works in git too, but the manifest was hand-normalized in `ed8de5f`. Regenerate it with a script so it can't drift.
- The shooter README's replay instructions use `bash run.sh script_absolute_path` (`CAD/shooter/R102-R103/README.md:8`), but no `run.sh` exists anywhere in the repo.
- P6 and P4 write STEP/BREP files into the source folder. They're gitignored, but write them to a build directory anyway.

---

## Prefer goBILDA over printed parts: where it fits

| Printed / custom now | Where | goBILDA (or REV) replacement |
|---|---|---|
| Hood pitch sectors and 22T pinions on heat inserts | `assembly98.csv` H/Sector_*, H/Pinion_* | goBILDA gear on 8 mm REX shaft + servo hub; 1611-0514-4008 bearings |
| 1 mm flat bearing faces | H/BearingFace_* | 1611-0514-4008 flanged bearings |
| Printed carriage cheeks + bronze on 6 mm rods | H/Orange_±1, H/Bronze_*, H/Guide_rod_* | goBILDA channel carriage on 8 mm REX + flanged bearings, or drop the slide |
| Encoder follower, housing, lid, disc | Y08 `proto.py`, Y/Encoder_* | goBILDA gear + REX shaft in channel bracket + REV Through-Bore |
| R93 keeper / R95 guide with captive locknut sockets | `R99/PARTS.csv:10-13` | goBILDA 1145-0008-0064 Grid Beam (already in the BOM) as the rail, plain M4 2800-series screws into its threads, no captive nuts |
| R94 6061 web/deck/stop plates | `R99/PARTS.csv:4-6` | goBILDA pattern plate or U-channel cut to length; stop from a 1502 pin |
| Intake lead-in forks, fences, toe lip | `intake/bed/BOM.csv:12-13` | goBILDA 48 mm Gecko or Vector on REX as an active lead-in; fences from pattern plate |
| Printed paddle blade | `transfer/paddle/BOM.csv:6`, `grid-link` | Keep printed (it has to be shaped). Mount it on 3308-0008-0003 Grid-Links as P2 does. **Make it 2 mm thick at the lip, not 1.5 mm.** |
| R102 bearing allowances / bridges (rejected) | `shooter/R102-R103/PARTS.csv:3,6` | 1611-0514-4008 in a goBILDA pattern plate bolted to the tower grid |

Printing is still fine for ball-contact guides that have to follow a curve (the outlet arcs and the paddle blade). Anything that carries load, sets a ratio, or holds a bearing should be stock.

---

## What got better since the Dec 13 snapshot (`bd38dce`)

1. **R53 was rejected properly.** Hard-hardware interference (16T pulleys sharing interior points, −5.6 / −5.7 mm sphere clearance) is clear evidence, not a soft squeeze argument. `CAD/integration/R99/RESUME.md:5`
2. **The paddle lift dropped size-dependent squeeze from the lower path,** so yaw independence holds up to the deck without indexing. `CAD/transfer/common/README.md:5`
3. **P4 found and avoided the turnover clash.** Reversing the paddle on the straight run instead of wrapping it around the sprocket is the right call, backed by the 59-pose screen. `CAD/transfer/grid-link/P3-NOTES.md:13-14`
4. **More goBILDA stock:** the Grid-Link paddle uses stock steel chain links and REX sprockets instead of drilling a timing belt. `CAD/transfer/grid-link/README.md:2`, `CAD/transfer/REVIEW-STATUS.md:6`
5. **P6 cut the paddle entry angle from 39.5° to 13.1°** and raised belt clearance from 1.41 to 2.44 mm, and its analytic part reproduces exactly from the repo. `CAD/transfer/P6-entry/README.md:7-8`
6. **P7 keeps the bed independent of the reversing paddle without a ninth motor.** That's the correct architecture choice. `CAD/transfer/P7-bed-drive/README.md:3`
7. **Reproducibility improved:** there's a SHA256 manifest (passes), vendor archive hashes for the goBILDA STEPs, and four local reproducers that run clean from a bare clone.
8. **The READMEs are honest:** every claim is scoped, and "contact is not capture" and "clearance is not traction" are said repeatedly. Keep that.

---

## Top 5 actions before anything else is CAD'd
1. Assign the paddle motor port and place a real 5203 (finding 1).
2. Strip R53 from `assembly98.csv`, add the P4 cassette and motor, and rerun 18-inch sizing (finding 3).
3. Fix `rebuild.py` paths and imports and commit the vendor BREPs, so at least `assembly.py --task reference` runs from a clone (finding 4).
4. Bench-test R102 capture with stock parts at pitch ±20° before more envelope studies (finding 2).
5. Write the 2-week 5-module plan into the repo with a day-4 kill criterion (finding 10).
