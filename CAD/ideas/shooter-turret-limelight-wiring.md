# Ragnar V2: shooter, turret, Limelight and wiring ideas

Dec 14, 2026. Ideas only: nothing here is built or tested.

## Top picks

Find out why the flywheel sags before redesigning the shooter, keep the AndyMark turret bearing and the Axon, and run every turret wire as one harness through a ring-shaped cable carrier. Everything here is a brainstorm: nothing is built or tested, and figures marked as estimates are mine, not measured.

1. **Shooter:** run a 5-shot logged burst first (15 minutes). It tells you whether the sag is the battery, too little flywheel mass, or belt slip that the motor encoder can't see.
2. **Flywheel:** add about 300 g of steel at about 40 mm radius across the two wheels (estimate), and read speed from the wheel shaft, not the motor.
3. **Hood compression:** let the servo throw a lever onto a hard stop for each ball size, so the ball pushes on the stop and not on the servo.
4. **Turret:** keep the am-5039 bearing (its 145 mm hole passes the 91.44 mm Nectar with room for the paddle), keep the Axon at 2.5:1, mount it on slots to kill backlash, and move the battery to the chassis.
5. **Homing:** the 4:1 HexBore is already absolute within ±45° of the center mark, so start every match inside that window and add one magnetic switch at center as a check.
6. **Limelight:** mount it on the fixed shooter tower, not the pitching hood, with its USB-C strain-relieved.
7. **Wiring:** yes to a cable carrier, laid flat in a C-shaped track around the bearing, giving about ±135° of turret travel. All turret cables unplug at one connector panel, so the turret comes off as a module.

## Shooter

The sag after about 3 shots most likely comes from too little stored energy in the wheel, plus belt slip that the code can't see. Today two bare 5203 motors (6000 RPM, 28 ticks per rev) drive the Rhino wheels through one 3-pulley GT2 belt, and speed is read from motor 1's encoder (`FlywheelPair.java`). If that belt slips, the code reads full speed while the wheel runs slow.

### Test before changing anything

Spin to shot speed, feed 5 balls about 1 second apart, and log RPM, motor power and battery volts each loop. Then read the log against this table.

| What the log shows | Likely cause | Fix |
| --- | --- | --- |
| Power sits at 1.0 and battery drops under about 11 V | Battery or motors at their limit | Fresh, fully charged battery; check XT30 and power wire gauge; slightly lower RPM with more compression |
| RPM drops 10% or more per ball and takes over 0.5 s to come back | Not enough flywheel mass | Add mass (below) |
| RPM looks steady but balls land short | Belt slip, wheel slower than motor | Encoder on the wheel shaft, tighter belt or direct drive |
| Speed fades slowly across a whole match | Motors heating | Shorter pre-spin, lower idle speed between shots |

### Ranked options

1. **Flywheel mass.** To lose only about 5% speed per ball, the wheel should hold about 10 times the energy a shot takes. Assuming 2 to 3 J per shot (estimate), aim for about 25 J at 3000 RPM, which is roughly 5 × 10⁻⁴ kg·m². That is about 300 g of steel at 40 mm radius, split across both wheels. The easy build is a printed hub that bolts to each Rhino wheel and holds a symmetric ring of steel M5 bolts and nuts or stacked steel washers. Spin-up from rest grows to about 1 to 2 s (estimate), so keep pre-spinning on Triangle.
2. **Drive and speed sensing.** Give each motor its own short belt, or put the motors directly on the wheel shaft one on each side, so one worn belt can't slow both. Put a REV Through Bore Encoder (REV-11-1271) on the wheel shaft so the code sees the wheel's real speed.
3. **Compression on hard stops.** The review found the ball back-drives the compression cam. Instead, the servo swings a short lever into a hard stop for Pollen and a second hard stop for Nectar, so shot loads go into the stops. Use an Axon in position mode for this, since it only needs two positions.
4. **Passive anti-backspin rollers in the hood.** Keep them, since the review called them the best idea in the V2 CAD. Use goBILDA bearings on fixed shafts so each roller swaps with one bolt.
5. **Pitch.** Put the hood pivot on the wheel axis so the ball's contact arc stays the same at every pitch. Arrange the hood so its own weight always loads the sector gears in one direction, which takes out the gear lash without springs. Add a hard stop at the lowest pitch as the zero.
6. **Ball-type sensing.** A color or distance sensor at the top of the paddle lift can tell Pollen from Nectar and set compression before the ball reaches the hood.
7. **Simpler option worth a test.** With the turret aiming, RPM alone may cover your shot distances with a fixed or two-position hood. If a quick test shows that, drop the pitch servo and its gears.

Hood surfaces take ball wear, so print them in PETG and add a replaceable wear strip where the ball rubs. Filament picks for every part are in the table under Parts and build split.

## Turret drive and gear

Keep the Axon and the 200T/80T (2.5:1) gear, and fix backlash and small-move response; switch to a motor only if a motor port frees up. The Axon has plenty of torque here: swinging a turret of about 2.5 kg fast needs roughly 10 kg·cm at the ring, about 4 kg·cm at the servo (estimate). An Axon MAX turns roughly 80 to 90 RPM in continuous mode (approximate), so 2.5:1 gives about 200°/s, or 90° in about half a second.

| Rank | Change | What it fixes | Effort |
| --- | --- | --- | --- |
| 1 | Program the Axon with the Axon programmer: smallest deadband, full PWM range | Small aim corrections that do nothing because they sit inside the deadband | 10 minutes |
| 2 | Mount the Axon on a plate with slots, push the pinion into the ring, then tighten | Gear backlash and turret wobble | One printed plate |
| 3 | Print the ring gear flat on the bed in PETG-CF, at least 10 mm face width, solid infill at the teeth | Worn or skipping printed teeth | One reprint |
| 4 | goBILDA 5203 motor (435 RPM, 5203-2402-0014) with a pinion of about 5:1 | Turret position read from the motor's own encoder, stiffer hold | Needs a free motor port |
| 5 | Belt around the ring instead of a gear | Backlash | Skip: needs a custom belt length and a tensioner |

The motor option is blocked by ports today. Drive 4, flywheel 2, intake 1 and paddle lift 1 fill all 8. It opens only if the intake and the lift share one motor, which the intake thread may suggest anyway.

In code, add a small minimum power so the turret always moves when it's off target, and a slow zone near the soft limits.

## Turret structure and homing

Keep the AndyMark am-5039 turntable bearing (145 mm ID, 203 mm OD), because its hole is the only one of the options that leaves real room for the paddle lift around a 91.44 mm Nectar.

| Bearing | Hole | Room per side around Nectar | Verdict |
| --- | --- | --- | --- |
| AndyMark am-5039 (on the robot now) | 145 mm | about 27 mm | Keep |
| goBILDA 120 mm thin bearing, 1600-0001-0120 ($99.99, 136 mm OD) | 120 mm | about 14 mm | Too tight for paddle arms and guides |
| goBILDA Gear-Driven Turret, 3208-0004-0001 ($169.99) | 105 mm | about 7 mm | Too small, and out of stock |

### Layout

- **Keep the hole clear.** No bolts, wires or gears inside the 145 mm circle. The pinion, encoder, index switch and cable track all sit outside the bearing.
- **Battery off the turret.** Put it on the chassis, low and toward the back, in a slide-in holder with one strap. That cuts turret mass and stops the turret from carrying the main power lead.
- **Deck.** A printed adapter ring turns the am-5039 bolt holes into the goBILDA 8 mm pattern. Two goBILDA 1120-series U-channels stand on it as shooter towers, one on each side of the ball path, and carry the Rhino axle bearings.
- **Module.** Bearing, deck, drive, encoder and towers come off the chassis as one unit: four bolts and one harness plug.

### Range

Today the ball feed limits the turret to ±45°. With the paddle lift going straight up the center, the feed no longer cares where the turret points, so only the wires limit it. A ring-track cable carrier (see Wiring) allows about ±135°. The code should never cross a limit and should turn the long way round when the short way would.

### Homing without a sweep

At 4:1, the HexBore makes one turn per 90° of turret, so its reading is unique within ±45° of the center mark. Start every match with the turret inside about ±40° of the INIT mark and the position is known at boot with no sweep. During the match the code counts encoder wraps to cover the wider range.

Add a REV Magnetic Limit Switch (REV-31-1462) on the chassis with a magnet on the turret at center. Each time the turret passes center, the code checks its count and corrects it if a wrap was missed. Gearing the encoder down to under one turn over ±135° would need a follower gear of 150 teeth or more, which isn't worth the size.

## Limelight mount

The Limelight fits on the turret: bolt it to the outside face of one fixed shooter tower, above and behind the Rhino axle, facing forward and tilted up at the goal tag. The goBILDA listing for the Limelight 3A (3122-0002-0001) gives 93 g with hardware, USB-C, and threaded mounting that takes goBILDA's M4 screws, so it bolts straight to a U-channel or a goBILDA 1-side 2-post pattern mount (1231-0048-0001, $6.99) with no printed adapter.

- **Not on the hood.** The hood pitches, so a camera there changes angle every shot and the code would have to correct for it.
- **Clear of the ball.** Keep the lens and its USB plug outside the ball's exit path and the hood's ±12° swing. Check this in CAD at both pitch extremes.
- **Cable.** Use a right-angle USB-C cable to the Control Hub, zip-tied to the tower within 5 cm of the plug, and run it through the cable carrier with the other turret wires.
- **Height.** Higher is better for seeing the tag over other robots, but the robot must still fit the 18 in start box.

| Option | Gains | Costs |
| --- | --- | --- |
| 1. Turret, on a fixed tower (pick) | Tag stays in view wherever the turret points, so aim can be corrected from the camera | USB cable crosses the turret joint |
| 2. Chassis, front, tilted up | No moving cable; simplest | Tag leaves view when the robot faces away, so aim leans on odometry and the turret encoder, with the camera only correcting position |

## Wiring

A cable carrier is worth it, but laid flat in a C-shaped track around the bearing rather than hanging in the air, and paired with one turret harness that unplugs at a single panel. With the ball going up the center, the wires can't use the middle, so they have to go around the outside.

About 8 cables cross the turret joint: 2 flywheel motor power leads, 1 flywheel encoder, the pitch servo, the compression servo, the Limelight USB, and any receiver motor or ball sensor on the turret.

### Ranked options

1. **Ring-track cable carrier (pick).** The carrier lies on its side in a printed C-shaped channel around the am-5039. One end bolts to the chassis, the other to the turret, and turning the turret rolls the loop around the channel, giving about ±135°. Size the carrier to the cables and fill it no more than about 60%. goBILDA's Cable-Carrier Chain (2924-1015-1000, 10 × 15 mm, 1 m, $19.99) is probably too small for all 8 cables, so plan on a carrier with roughly 15 × 30 mm inside, or two goBILDA carriers stacked.
2. **Loose service loop in spiral wrap.** Fine up to about ±90° and costs nothing, but it snags on mechanisms and gets pinched. Keep it as the fallback.
3. **Expansion Hub on the turret.** Then only power, the hub-to-hub data cable and the Limelight USB have to cross for the shooter. The catch is ports: chassis motors (drive 4, intake 1, lift 1) outnumber the Control Hub's 4 ports, so 2 motor cables would cross back the other way. Only worth it if the intake and lift share a motor.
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

Most of this uses parts the team already has; check stock before ordering anything.

| Part | SKU | Qty | Use |
| --- | --- | --- | --- |
| AndyMark turntable bearing, 145 mm ID | am-5039 | 1 (have) | Turret bearing |
| AndyMark HexBore absolute encoder | am-5200 | 1 (have) | Turret position |
| REV Magnetic Limit Switch | REV-31-1462 | 1 | Turret center check |
| REV Through Bore Encoder | REV-11-1271 | 1 | Flywheel wheel speed |
| goBILDA 1120-series U-channel | length to fit | 2 | Shooter towers |
| goBILDA 1-side 2-post pattern mount | 1231-0048-0001 | 1 to 2 | Limelight mount |
| Limelight 3A | 3122-0002-0001 | 1 (have) | Camera |
| Cable carrier, about 15 × 30 mm inside | any brand, about 1 m | 1 | Turret wires (or two goBILDA 2924-1015-1000) |
| Steel M5 bolts and nuts or steel washers | about 300 g total | 1 set | Flywheel mass |
| Servo extension clips, labels, zip ties |  | 1 set | Harness |

### Filament

Pick from what the team has: PLA, PETG, TPU, PLA-CF and PETG-CF. PLA-CF is the stiffest, so it suits flat structure; PETG-CF is tougher and takes hits and wear better, so it suits gears and anything that gets bumped.

| Part | Filament | Why |
| --- | --- | --- |
| Ring gear and turret pinion | PETG-CF | Teeth take shock loads; PETG-CF chips less than PLA-CF |
| Deck adapter ring, slotted Axon plate, Limelight bracket | PLA-CF | Stiff and flat; keeps the gear mesh and camera angle from flexing |
| Flywheel weight hubs | PETG-CF | Spins fast and holds steel; tougher if a bolt loosens |
| Hood ball surfaces and wear strip | PETG | Smooth, slides well, cheap to reprint |
| Anti-backspin roller tires | TPU | Grips the ball without marking it |
| Cable carrier C-track | PLA | No load; fastest to print |

Keep PLA and PLA-CF parts away from motors and the hubs, since PLA softens with heat.

### Who builds what

These four modules can go in parallel; the intake and paddle lift are the fifth.

1. **Turret base:** printed deck adapter, ring gear reprint, slotted Axon plate, index switch, battery moved to the chassis.
2. **Shooter towers and flywheel:** U-channel towers, flywheel weight hubs, new belts or direct drive, wheel-shaft encoder.
3. **Hood:** compression lever and two hard stops, anti-backspin rollers, pitch pivot on the wheel axis.
4. **Wiring:** C-shaped carrier track, turret harness and connector panel, Limelight mount and cable.

Test gates before joining modules: the 5-shot burst holds RPM within about 5%, the turret boots to the same position 10 times in a row, and the turret sweeps its full range 20 times without a cable pulling tight.

### Sources

- [goBILDA turrets and bearings](https://www.gobilda.com/turrets/)
- [goBILDA Cable-Carrier Chain](https://www.gobilda.com/cable-carrier-chain-10mm-x-15mm-1-meter-length/)
- [goBILDA Limelight 3A](https://www.gobilda.com/limelight-3a-smart-camera/)
- [Ragnar V2 CAD: harsh review](https://claude.ai/artifact/ScyoHLQDFNnMqSUJB2oDwg)
- Bearing size from the am-5039 STEP name in the V2 CAD; flywheel setup from `FlywheelPair.java` on main.
