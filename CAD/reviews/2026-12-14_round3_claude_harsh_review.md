# Ragnar V2 harsh review, round 3

Dec 14, 2026 · Claude review of cad/ragnar-v2 through 8ef5836 (fbcd3f9 plus the I35/I36 integration update)

## Verdict

At fbcd3f9 the robot still won't work every match, and ten people still can't each build a module and bolt them together without rework. Today's three commits only touched the top handoff, and they made it more complicated, not more robust.

- **Works every match:** no. The top handoff now clears the hood at every turret angle, but only by about 0.89 mm, with ±1 mm ball drift, no paddle in the scene and about 1.1 to 1.25 mm of tire bite. Nothing feeds the ball yet.
- **Ten builders in parallel:** no. There is still no assembled robot, the newest bracket lands on two other modules' faces, and no module has a drawn, fixed interface.
- **Direction:** I33 adds a third size-change motion to the upper feed (guide 28 mm, compression 20.7 mm, receiver 7.5 mm per side), none with an actuator. That moves away from round 2's advice to drop Nectar.

The repo is honest about all of this: every study is marked HOLD with no fabrication approval, and I33 says its own 0.615 mm gap is "not usable as fabrication margin."

## What changed since this morning and versus round 2

Three commits landed on cad/ragnar-v2 after the 3a462e8 re-review. Only the top handoff changed; every other round 2 item is untouched.

| Commit | What it adds | Effect on round 2's list |
| --- | --- | --- |
| fbcd3f9 (Dec 14, 3:21 PM CT) | I33 receiver slider: one saddle per side slides 7.5 mm for the size change, landing on the hood spine and tower with two M4 screws and two placeholder 4 mm pins | Top handoff more complex; size-change problem (#5) worse; module coupling (glued modules) worse |
| d79c667 (Dec 14, 11:37 AM CT) | I21 upper handoff: goBILDA 1611 bearings in the receiver, R95 guide trimmed to stop intruding, checked at 117 turret angles and 5 hood pitches | Top handoff (#2) partly better on clearance; feeding still not solved |
| be5f3d0 (Dec 14, morning) | CAD/ideas/ markdown files, marked ideas only | None; no geometry |

Round 2's recommendations were not taken up: Nectar is still in, there is no V1.5 fallback, the turret still sweeps ±145°, and there is still no lift trial on the calendar.

## Ranked problems with file:line

Worst first. "WP/" means CAD/shooter/P11-upper-handoff/whole-path/ and "RI/" means CAD/transfer/rear-idler/.

1. **There is still no robot, only parts studies.** CAD/CURRENT.md:3 says the R99 snapshot still contains the rejected R53 and no integrated robot exists; :15 still lists jam clearing as an open gate. Nobody can check fit, weight, wiring or service on the whole machine, and every module interface is still a guess.
2. **The top handoff clears by under 1 mm and still can't feed.** WP/I21-UPPER-HANDOFF.md:11 gives 0.891 mm (Pollen) and 0.895 mm (Nectar) minimum margins, below FDM tolerance. The study only drifts the ball ±1 mm (handoff21\_stock\_bearing.py:77) and moves it on a straight 35° line (:81). The paddle and chain aren't in the scene (:53–59), so round 2's 0.0 mm paddle-pad hit at −145° is not re-checked. I21:7 admits there is no powered traction, feed rate, supports or keeper. The Rhino tires bite only 1.14–1.25 mm at the end of the push (handoff21-23.json), the same thin grip round 2 flagged.
3. **I33 adds a third unpowered size-change motion with 0.12 to 0.6 mm fits.** Each receiver saddle slides 7.5 mm per side (WP/I33-slider/I33-COMMON-SLIDER-HOLD.md:3), on top of the guide's 28 mm shift and the 20.7 mm compression slide (upper32\_slider.py:58, :61). None has an actuator, stop or keeper. Mid-change the bearing passes the guide at 0.615 mm (I33:5–12) and the 4 mm pin sits in a 4.25 mm bore with 0.121 mm per side and no misalignment allowance (upper32\_slider.py:39–40). One bumped saddle in a match means a jam. I33:14 itself says not to solve this in software.
4. **The lower seat can still let the ball through.** RI/seat04.py:75 still says the rear top is a shallow detent that continuous drive can override. Round 2's double-feed risk at the bottom handoff stands.
5. **The lift path is still only proven straight ahead.** RI/lift07.py:82–91 screens y = −1/0/+1 mm at zero turret yaw, one chain phase, up to Z155.43, and its output files (lift07.json, engage08B.json) aren't committed. I21 checks the top handoff at all yaws, but the lift below it has never been checked away from 0°.
6. **Lift shaft retention and motor service are unchanged.** RI/I13-GROUNDED-MOUNT.md:7 says the beams go in before the wheel; :8 and :15 have the motor slide 24 mm and drop 88 mm with the robot raised, belt release not shown; :17 says the 168 mm shaft is flush with no collar room and a 192 mm shaft hits a gearbox.
7. **The trimmed guide's strength is unchecked.** WP/I21-UPPER-HANDOFF.md:3 keeps 88.0% of the guide's volume (13,437 to 11,826 mm³ in guide17\_relief.json) and says "recheck support strength". Nothing does.
8. **Modules are still glued together, now one more.** The I33 root bracket bolts across the hood spine and the tower faces (I33:3), so the shooter and tower builders share a part. Round 2's shared items (I10 bridge, I13 plate on the drive bridge, I06 shared fasteners, P7 shared motor, battery on intake) are all still there.
9. **Power-on state, wiring, battery and motors are unchanged.** CURRENT.md:13 still says 7–8 of 8 motors. The 4.375 turret encoder ratio still has no unique startup position. There is still no wiring plan and no battery mount.
10. **The checks can't catch a regression.** verify\_handoff21.py and verify\_recorded\_i33.py only re-read saved JSON; they never rebuild geometry. The studies that do rebuild need a private fixture bank (RAGNAR\_R103\_DIR, GRID\_BANK) that isn't in the repo, so builders can't regenerate a part after a change.
11. **Supply risk on the drive belts is unchanged.** RI/I09-LOWER-DRIVE.md:3 uses a 170 mm 5M belt from a third-party maker, and PARTS.csv still marks the 530 mm bed belt as unconfirmed.

## Module split for about 10 builders

As drawn, only two of ten modules could start today without waiting on someone else's part. A module is buildable in parallel only when it bolts to the chassis through its own plate, with its own fasteners, and no other module's part crosses that plate.

| Module | Can start now? | What blocks it |
| --- | --- | --- |
| Drive corners (4) | Partly | I13 lift plate drills into the drive's bearing bridge (I13:5); beams must go in before the wheel (I13:7) |
| Chassis frame | Yes | Needs a drawn hole pattern for every other module, which doesn't exist |
| Intake | No | Battery is on the intake; toe at Z3.5 still scrapes (round 2) |
| Lower handoff and seat | No | Shares the I10 bridge with the lift; seat bump unresolved (seat04.py:75) |
| Paddle lift | No | Path proven only at yaw 0 (lift07.py:82–91); shares the drive bridge |
| Turret ring and drive | No | Startup position not unique with 4.375 ratio; sweep still ±145° |
| Tower | No | I33 bracket lands on tower faces (I33:3) |
| Hood, rollers and receiver | No | Needs I33 and I21 to settle; three unpowered size-change motions |
| Pitch drive | No | Still on the hood; shares the motor budget |
| Electronics and wiring | Yes, as a plan | No wiring plan or battery mount exists to build to |

To get ten people working, draw the interface sheet first: one plate per module, four screws plus one plug, holes fixed on the chassis. Move the I33 bracket onto the hood alone, give the lift its own plate off the drive bridge, and take the battery off the intake. Round 2's 10-module plan still applies as written.

## What got better

The top handoff is the first part of the ball path checked at every turret angle, and it uses real goBILDA parts.

- **Every-angle check:** I21 sweeps 117 turret angles in 2.5° steps over ±145° and 5 hood pitches from −20° to +20° (I21-UPPER-HANDOFF.md:11). Results barely change with pitch, which is good news for the pitch design.
- **Stock bearings:** the receiver now runs on goBILDA 1611 bearings, 1.498 mm from the hood, instead of printed rollers.
- **Guide no longer hits the ball:** the R95 guide used to overlap the ball path by about 768 mm³ (Pollen) and 763 mm³ (Nectar); the I17 trim clears both with 0.93–0.99 mm left (guide17\_relief.json).
- **Editable parts:** I33 ships four BREP solids, each a single valid solid, so a builder can open the saddle and bracket in any CAD tool.
- **Honest limits:** I33:14 flags its own 0.615 mm gap as unusable and says not to fix it in software, and CURRENT.md now admits the turret encoder ratio has no unique startup position.

## What I ran and could not verify

The repo's own checks pass at fbcd3f9, but most of them only re-read saved results.

| Check | Result |
| --- | --- |
| sha256sum -c SHA256SUMS | All files match |
| verify\_handoff21.py | Passes; re-reads saved JSON only |
| verify\_recorded\_i33.py | Passes; re-reads saved JSON only |
| I33 BREPs | All 4 load as single valid solids (saddle 1,172 mm³, bracket 1,927 mm³) |
| fork-bed/geometry.py | Rebuilds and matches its saved JSON exactly |
| verify\_lower09.py, verify\_mount13.py | Pass; re-read saved JSON only |

I couldn't rerun handoff21, upper32/33 or lift07: they need the private fixture bank (RAGNAR\_R103\_DIR, GRID\_BANK), which isn't in the repo. Nothing here was tested on a printed part. I made no changes to the repo.

## Update at 8ef5836: the combined lift, turret and handoff check

The I35/I36 commit is the first time the lift, turret and top handoff sit in one model, and it's real progress. But it checks only the last 30 mm of the ball's climb, sideways drift of ±1 mm, and no sensor exists in the repo. It is not a print-ready checkpoint, and Astra's own README says so (README.md:12).

### What the check really covers

| Question | Answer at 8ef5836 | Where |
| --- | --- | --- |
| Both balls? | Yes, Pollen and Nectar | integrated36\_ball.py:14 |
| Every turret angle? | Yes, 117 angles every 2.5° over ±145°, but only for the top departure | integrated36\_ball.py:23, :32 |
| Whole climb? | No. Parts are only kept if near a box from Z210 to Z240 around the top, and the ball starts at full lift height | integrated36\_ball.py:16, :20–22 |
| Lift moving while the turret turns? | No. The lift is frozen at full rise for the ball check; the hardware audit tries 3 lift heights at only 5 turret angles | integrated36\_ball.py:17; integrated35.py:73–75 |
| Realistic drift? | No. Sideways only, −1/0/+1 mm; no forward, back or up/down drift; ball moves on a straight 35° line | integrated36\_ball.py:34, :38 |
| Hood angles? | 3 pitches (−20°, 0°, +20°); the turret-side parts are always posed at −20° | integrated36\_ball.py:23–24 |
| Paddle in the scene? | Yes now, but only as "intended" contact: the fork sits at 0.0 mm (Pollen) and 0.002 mm (Nectar) at −145° and is never counted as a hit | I36-coupled-ball.json; integrated36\_ball.py:46–47 |
| Rebuilt by the verifier? | No. verify\_records.py only checks the saved JSON holds the expected numbers | verify\_records.py:1, :12 |

### Is 0.88 mm survivable on a real build?

Not as a hard clearance. The 0.883 mm (Pollen) and 0.951 mm (Nectar) gaps are nominal CAD with perfect parts, and they're the same numbers as I21 this morning: adding the lift and turret didn't find a closer part. Print shrink of 0.2–0.6% alone moves a part at the receiver's Y±76 mm seat by 0.15–0.45 mm, before turret ring play, layer lines, bolt slop and ball size variation.

It can survive only if a touch deflects the ball instead of catching it. That means chamfered lead-ins on the H/Outlet\_1 edge and the guide, so the soft ball brushes past. The 0.968 mm between the moving lift and the turret deck (I35 audit, Nectar at ±145°) is worse: that's two hard parts, and chain flex alone can close it. I'd ask Astra for at least 2 to 3 mm there.

### Can the lower-seat sensor stop a double-feed?

There is no sensor in this commit. A search of CAD/integration finds none; the audit lists "front bed belt drive and lower anti-double-feed sensor/positive containment" as still open (integrated35.py:19). Even once placed, a sensor can only tell the code to stop the bed belt. The seat's rear bump is still a shallow detent that continuous drive can push past (RI/seat04.py:75), so a late stop lets the second ball through. The fix is a physical stop or gate that holds the second ball, with the sensor as a backup. It also needs a free sensor port, and motors are already at 7–8 of 8.

### Size at the start of a match

The Pollen-down start pose is 448.9 × 434.4 × 422.9 mm, under 457.2 mm by only 8.3 mm, and the battery strap, harness and flower ramp aren't in it yet (README.md:10). Starting in Nectar mode is already 459.3 mm long, 2.1 mm over, so the robot must start in Pollen mode. Turning the turret to ±145° reaches 505–536 mm, and +20° hood pitch reaches 525.7 mm tall (I35-integrated-audit.json). Someone should check those against this season's extension rules.

### Still blocking a print-ready checkpoint

Astra's own open list (integrated35.py:19) is the right list, and none of it moved today:

1. Receiver drive, keeper, final pins, actuator and stops (the three size-change motions still have no motor).
2. Lift top shaft support and drive stops.
3. Front bed belt drive and a real anti-double-feed stop.
4. A mounted battery that comes out with everything else installed.
5. Wiring harnesses with strain relief through the turret's full travel.
6. Flower ramp mounting and deployment.
7. Tolerances, physical fit, load and repair, which no CAD study can prove.

Add to that a hole pattern for each module: the new I35-MODULE-INTERFACES-HOLD.md is a list of shared boundaries, "not a drilling pattern" (README.md:8), and every row still names a shared part. Print the receiver and guide as one test piece first and measure the real gap before anything else.
