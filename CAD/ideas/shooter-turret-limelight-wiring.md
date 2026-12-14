# Ragnar V2: shooter, turret, Limelight and wiring ideas

Dec 14, 2026. Ideas only: nothing here is built or tested.

## Top picks

The V2 shooter's first problem is getting the ball from the paddle lift into the flywheel; after that, put the compression cam on hard stops and speed up the turret. Everything here is about the Ragnar V2 CAD on `cad/ragnar-v2` and is a brainstorm: nothing is built or tested, and figures marked as estimates are mine, not measured. The old robot shows up only as lessons.

1. **Ball into the flywheel:** a Pollen rising up the turret center misses the 96 mm Rhinos by about 6.4 mm. Switch to 120 mm Rhinos or move the axle 12 to 15 mm back, so the wheel grabs the ball while the paddle is still pushing.
2. **Compression:** have the eccentric cam push the slide into a hard stop at each ball size, so the ball can't back-drive the servo.
3. **Pitch:** test on the current robot whether RPM alone covers your shot distances. If it does, drop the pitch Axon, both sectors, both pinions and the sync shaft.
4. **Flywheel:** the two goBILDA steel flywheels are a good start; add a second pair if speed drops more than about 5% per shot.
5. **Turret speed:** the 26T Axon pinion on the 140T ring is strong but slow, roughly 95°/s (estimate). A 40T pinion gives about 145°/s, or a 312 RPM motor on the spare motor port gives far more.
6. **Homing:** the HexBore follower (140T to 32T) reads uniquely within ±41° of center, so start every match inside about ±35° and add one magnetic switch at center as a check.
7. **Limelight:** on a fixed shooter tower, not the pitching hood.
8. **Wiring:** yes to a cable carrier, laid flat in a C-shaped track around the bearing for the ±145° the CAD sweeps. All turret cables unplug at one panel, so the turret comes off as a module.

## Shooter

The V2 shooter loses the ball at the handoff: the Rhino axle sits 90 mm forward of the turret center, but a 96 mm Rhino plus a Pollen only reaches 83.6 mm, so a Pollen pushed straight up the center misses the wheel by about 6.4 mm. The CAD notes also find nothing holding the ball between the paddle letting go and the wheel grabbing it (`transfer/paddle/README.md`, `shooter/R102-R103/README.md`).

### The V2 shooter as drawn

- **Flywheel:** one 6000 RPM 5203 motor (5203-2402-0001) drives the axle 1:1 through 16T HTD pulleys.
- **Wheels:** two 96 mm Rhinos (3601-0014-0096), each with a goBILDA steel flywheel (3628-0032-0082: 82 mm, 152 g, 1651 g·cm²).
- **Compression:** an eccentric cam slides the hood 21.7 mm further out for Nectar.
- **Pitch:** one Axon turns paired 22T pinions on 60T sectors (2.73:1) through a shared shaft, about ±20° in the studies.
- **Hood:** passive sleeves and rollers along the ball path.

### Ranked improvements

1. **Make the wheel catch the ball where the lift delivers it.** Best first:
   - Swap to 120 mm Rhinos (3601-0014-0120). Wheel plus ball then reaches 95.6 mm for Pollen and 106 mm for Nectar, past the 90 mm axle offset, so both balls meet the wheel while the paddle is still pushing. The top of the wheel rises 12 mm, so recheck the 18 in start height.
   - Or move the Rhino axle 12 to 15 mm back toward the turret center. Same effect with 96 mm wheels, but the hood and compression slide move with it.
   - Or add a short turret-mounted ramp above the center that tips the rising ball forward into the wheel. It works at any turret angle because the ball always arrives on the center, but it's one more place to jam.
2. **Put compression on hard stops.** The review found the ball back-drives the eccentric. Have the cam push the slide into a hard stop at each ball size, or swing just past dead center onto the stop, so shot loads go into the stop. With only two positions, run that Axon in position mode.
3. **Settle pitch with a test before building it.** On the current robot, check whether RPM alone covers your shot distances with a fixed or two-position hood. If it does, V2 can drop the pitch Axon, both sectors, both pinions and the sync shaft. If pitch stays, add a hard stop at the low end as the zero, and let the hood's weight load the gears one way so lash doesn't show.
4. **Flywheel energy.** The two steel flywheels give about 3.3 × 10⁻⁴ kg·m², about 16 J at 3000 RPM. If a shot takes 2 to 3 J (estimate; it depends on ball mass), the wheel loses 6 to 9% speed per ball. A second pair of 3628-0032-0082 halves that. One 6000 RPM motor spins two flywheels to 3000 RPM in about 1 s and four in about 2 s (estimates), so keep the wheel pre-spun and test 5-shot bursts as soon as the shooter runs.
5. **Anti-backspin rollers.** Keep them; the review called them the best idea in V2. Give them TPU tires on goBILDA bearings so each swaps with one bolt.
6. **Jam access.** Hold the hood cover on with two quick-release pins, or two bolts reachable from outside, so a stuck ball comes out without taking the shooter apart.
7. **Ball-type sensing.** A color or distance sensor at the top of the lift can tell Pollen from Nectar and set compression before the ball arrives.
8. **Wheel speed sensing.** The motor encoder sees the motor, not the wheel. A REV Through Bore Encoder (REV-11-1271) on the axle shows real wheel speed if the HTD belt ever skips. Low priority with a 1:1 belt.

Hood surfaces take ball wear, so print them in PETG and add a replaceable wear strip where the ball rubs. Filament picks for every part are in the table under Parts and build split.

## Turret drive and gear

V2 drives a 140T ring on the am-5039 bearing with a 26T pinion on an Axon (5.38:1), which has far more torque than needed but is slow: roughly 95°/s, so a 180° swing takes about 2 s (estimate, from an Axon turning about 85 RPM in continuous mode). Swinging a 2.5 kg turret quickly needs only about 10 kg·cm at the ring (estimate), so V2 can trade torque for speed.

| Rank | Change | What it gets you | Effort |
| --- | --- | --- | --- |
| 1 | Bigger pinion, about 40T (3.5:1) | About 145°/s, still plenty of torque | Reprint the pinion and move the Axon mount out |
| 2 | Program the Axon with the Axon programmer: smallest deadband, full PWM range | Small aim corrections actually move the turret | 10 minutes |
| 3 | Mount the Axon on slots, push the pinion into the ring, then tighten | Less gear backlash and turret wobble | One printed plate |
| 4 | 312 RPM 5203 motor (5203-2402-0019, the V2 intake motor) on the 26T pinion | About 58 RPM at the turret, around 350°/s, with its own encoder | Needs the spare motor port |
| 5 | Belt around the ring instead of a gear | Less backlash | Skip: needs a custom belt length and a tensioner |

V2 uses about 7 motors (drive 4, flywheel 1, intake 1, paddle lift 1), so one port may be free. The turret or a powered ball receiver at the hood can have it, not both.

In code, add a small minimum power so the turret always moves when it's off target, and a slow zone near the hard stops.

## Turret structure and homing

Keep V2's AndyMark am-5039 turntable bearing (145 mm ID, 203 mm OD), because its hole is the only option that leaves real room for the paddle lift around a 91.44 mm Nectar.

| Bearing | Hole | Room per side around Nectar | Verdict |
| --- | --- | --- | --- |
| AndyMark am-5039 (in V2) | 145 mm | about 27 mm | Keep |
| goBILDA 120 mm thin bearing, 1600-0001-0120 ($99.99, 136 mm OD) | 120 mm | about 14 mm | Too tight for paddle arms and guides |
| goBILDA Gear-Driven Turret, 3208-0004-0001 ($169.99) | 105 mm | about 7 mm | Too small, and out of stock |

### Layout

- **Keep the hole clear.** No bolts, wires or gears inside the 145 mm circle. The pinion, encoder, index switch and cable track all sit outside the bearing.
- **Battery under the turret.** V2 keeps it on the chassis, which is right, but the CAD notes the clear column narrows to about 127 mm at the battery strap. The lift and the battery leads share that space, so route the battery leads out to the side, not up the middle.
- **Hard stops.** V2 has stop posts at the ends of travel; keep them as the last line of defense behind the code limits.
- **Module.** Bearing, deck, drive, encoder and towers come off the chassis as one unit: four bolts and one harness plug.

### Range

The V2 studies sweep the turret ±145°, and with the ball going up the center the feed works at any angle, so only the wires limit range. The ring-track cable carrier (see Wiring) has to be sized for that full ±145°. The code should never cross a limit and should turn the long way round when the short way would.

### Homing without a sweep

The HexBore rides a 32T follower on the 140T ring (4.375:1), so it makes one turn per 82° of turret and its reading is unique within ±41° of center. Start every match with the turret inside about ±35° of the center mark and the position is known at boot with no sweep. Over ±145° the encoder turns about 3.5 times, so during the match the code counts wraps.

Add a REV Magnetic Limit Switch (REV-31-1462) on the chassis with a magnet on the turret at center. Each time the turret passes center, the code checks its count and corrects it if a wrap was missed. Gearing the encoder to under one turn over ±145° would need a follower bigger than the ring, so it isn't an option.

## Limelight mount

The Limelight fits on the turret: bolt it to the outside face of a fixed shooter tower (the CAD's `H/Tower_L` or `H/Tower_R`), above and behind the Rhino axle, facing forward and tilted up at the goal tag. The goBILDA listing for the Limelight 3A (3122-0002-0001) gives 93 g with hardware, USB-C, and threaded mounting that takes goBILDA's M4 screws, so it bolts to goBILDA structure or a 1-side 2-post pattern mount (1231-0048-0001, $6.99) with no printed adapter.

- **Not on the hood.** The hood pitches, so a camera there changes angle every shot and the code would have to correct for it.
- **Clear of the ball.** Keep the lens and its USB plug outside the ball's exit path and the hood's swing, about ±20° in the V2 studies. Check this in CAD at both pitch extremes.
- **Cable.** Use a right-angle USB-C cable to the Control Hub, zip-tied to the tower within 5 cm of the plug, and run it through the cable carrier with the other turret wires.
- **Height.** Higher is better for seeing the tag over other robots, but the robot must still fit the 18 in start box.

| Option | Gains | Costs |
| --- | --- | --- |
| 1. Turret, on a fixed tower (pick) | Tag stays in view wherever the turret points, so aim can be corrected from the camera | USB cable crosses the turret joint |
| 2. Chassis, front, tilted up | No moving cable; simplest | Tag leaves view when the robot faces away, so aim leans on odometry and the turret encoder, with the camera only correcting position |

## Wiring

A cable carrier is worth it, laid flat in a C-shaped track around the bearing rather than hanging in the air, and paired with one turret harness that unplugs at a single panel. With the ball going up the center, the wires can't use the middle, so they go around the outside.

In V2, about 5 to 7 cables cross the turret joint: the flywheel motor's power lead and encoder, the pitch Axon (if pitch stays), the compression Axon, the Limelight USB, and any ball-type sensor or powered receiver on the turret. The turret drive, HexBore and index switch all sit on the chassis side, so they don't cross.

### Ranked options

1. **Ring-track cable carrier (pick).** The carrier lies on its side in a printed C-shaped channel around the am-5039. One end bolts to the chassis, the other to the turret, and turning the turret rolls the loop around the channel. Size it for the full ±145° the CAD sweeps, and check the length in CAD before buying. Fill it no more than about 60%. goBILDA's Cable-Carrier Chain (2924-1015-1000, 10 × 15 mm, 1 m, $19.99) may be tight for 7 cables, so plan on two stacked, or one carrier with roughly 15 × 30 mm inside.
2. **Loose service loop in spiral wrap.** Fine up to about ±90° and costs nothing, but it snags on mechanisms and gets pinched. Keep it as the fallback.
3. **Expansion Hub on the turret.** Then only power, the hub-to-hub data cable and the Limelight USB cross. The catch is ports: chassis motors (drive 4, intake 1, lift 1) outnumber the Control Hub's 4 ports, so 2 motor cables would cross back the other way. Only worth it if the intake and lift share a motor.
4. **Slip ring.** Skip. One with a hole big enough for the ball path is expensive and heavy, and a small one would block the center.
5. **Flat coiled cable (clock spring).** Skip. Hard to build and repair.

I couldn't find a writeup of how Theseus did theirs, so I haven't compared against it.

### Harness rules for the whole robot

- **One connector panel at the turret base.** Every turret wire ends there in a plug, so the turret module comes off by unplugging one place. Build a spare turret harness.
- **Label both ends** of every cable with its port name from the robot config.
- **Strain relief** within 5 cm of every connector, zip-tied to structure, so a pull lands on the zip tie and not the plug.
- **Servo connector clips** on every servo extension, since those connectors pull apart easily.
- **Extension cables instead of stretched ones.** No cable should be tight at any turret angle or mechanism position.
- **Hubs side by side,** ports facing out and USB-C reachable without removing anything.
- **Keep the REV resistive grounding strap** on the frame.
- **Draw the wiring in CAD** as simple tubes, so cables get a planned path instead of whatever's left.

## Parts and build split

Most of this is already in the V2 CAD or in team stock; check stock before ordering anything.

| Part | SKU | Qty | Use |
| --- | --- | --- | --- |
| AndyMark turntable bearing, 145 mm ID | am-5039 | 1 (in V2) | Turret bearing |
| AndyMark HexBore absolute encoder | am-5200 | 1 (in V2) | Turret position |
| REV Magnetic Limit Switch | REV-31-1462 | 1 | Turret center check |
| goBILDA 120 mm Rhino wheel | 3601-0014-0120 | 2 (option) | Wheel reaches the ball at the handoff |
| goBILDA steel flywheel | 3628-0032-0082 | 2 more (option) | Second flywheel pair if speed drops per shot |
| Printed turret pinion, about 40T | printed | 1 | Faster turret |
| goBILDA 1-side 2-post pattern mount | 1231-0048-0001 | 1 to 2 | Limelight mount |
| Limelight 3A | 3122-0002-0001 | 1 (have) | Camera |
| Cable carrier, about 15 × 30 mm inside | any brand, length from CAD | 1 | Turret wires (or two goBILDA 2924-1015-1000) |
| REV Through Bore Encoder | REV-11-1271 | 1 (optional) | Real wheel speed |
| Servo extension clips, labels, zip ties |  | 1 set | Harness |

### Filament

Pick from what the team has: PLA, PETG, TPU, PLA-CF and PETG-CF. PLA-CF is the stiffest, so it suits flat structure; PETG-CF is tougher and takes hits and wear better, so it suits gears and anything that gets bumped.

| Part | Filament | Why |
| --- | --- | --- |
| Ring gear, turret pinion, pitch sectors | PETG-CF | Teeth take shock loads; PETG-CF chips less than PLA-CF |
| Compression cam and its hard stops | PETG-CF | Takes the ball load every shot |
| Slotted Axon plate, Limelight bracket, switch bracket | PLA-CF | Stiff and flat; keeps the gear mesh and camera angle from flexing |
| Hood ball surfaces and wear strip | PETG | Smooth, slides well, cheap to reprint |
| Anti-backspin roller tires | TPU | Grips the ball without marking it |
| Cable carrier C-track | PLA | No load; fastest to print |

Keep PLA and PLA-CF parts away from motors and the hubs, since PLA softens with heat.

### Who builds what

These four modules can go in parallel; the intake and paddle lift are the fifth.

1. **Turret base:** ring gear and 40T pinion, slotted Axon plate, HexBore follower, index switch, stop posts.
2. **Flywheel:** 120 mm Rhinos or the moved axle, steel flywheels, HTD belt and motor.
3. **Hood:** compression cam with hard stops, anti-backspin rollers, quick-release cover, and pitch only if the RPM-only test says to keep it.
4. **Wiring:** C-shaped carrier track, turret harness and connector panel, Limelight mount and cable.

Test gates before joining modules: the paddle hands both Pollen and Nectar into the wheel 20 times out of 20 at several turret angles, a 5-shot burst holds wheel speed within about 5%, the turret boots to the same position 10 times in a row, and it sweeps ±145° 20 times without a cable pulling tight.

### Sources

- [goBILDA turrets and bearings](https://www.gobilda.com/turrets/)
- [goBILDA Cable-Carrier Chain](https://www.gobilda.com/cable-carrier-chain-10mm-x-15mm-1-meter-length/)
- [goBILDA Limelight 3A](https://www.gobilda.com/limelight-3a-smart-camera/)
- goBILDA product pages for the steel flywheel (3628-0032-0082) and the 120 mm Rhino (3601-0014-0120)
- [Ragnar V2 CAD: harsh review](https://claude.ai/artifact/ScyoHLQDFNnMqSUJB2oDwg)
- V2 numbers from the CAD on `cad/ragnar-v2`: `integration/R99/assembly98.csv`, `studies/foundation/rig.py`, `transfer/paddle/README.md` and `shooter/R102-R103/README.md`.
