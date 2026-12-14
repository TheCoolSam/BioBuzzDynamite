# Ragnar V2: easier to print and assemble

Dec 14, 2026. Ideas only: nothing here is built or tested.

## Verdict

The robot gets easy to build when it prints only what touches a ball and bolts everything else from goBILDA stock, with 4 screw sizes instead of 18. Today's CAD is the opposite in three places: the structure is custom, the hardware list is a zoo, and the modules overlap so nobody can build one on their own bench.

What the R99 assembly list (`integration/R99/assembly98.csv`, branch cad/ragnar-v2) actually holds:

- **841 bodies:** 664 are stock goBILDA, REV or AndyMark parts, and about 120 are custom.
- **351 M4 screws in 18 kinds:** 12 socket head lengths (6 to 35 mm) and 6 button head lengths. Button heads take a 2.5 mm key and socket heads a 3 mm key, so the robot needs two tools just for M4.
- **About 20 spacer and standoff sizes:** each drive corner alone stacks 8 shims and spacers to set its miter mesh.
- **12 heat-set inserts,** with depth and grip marked unverified in the source.

The ten changes that matter most, in order:

1. Keep the current drivetrain and the AndyMark 200T turret ring. Do not print a 140T herringbone ring or build four miter corners.
2. Replace every printed structural plate (feet, bridges, frame brackets, guard and inner plates) with goBILDA channel, grid plate and block mounts.
3. Cut the hardware to M4 socket head 8, 12 and 20 mm, plus nylock nuts. One 3 mm hex key builds the robot.
4. Never print a gear that carries a shot load. Buy it, or print it in PETG-CF with a hard stop so the shot hits metal.
5. Print only ball-touching guides, paddles, covers, spacers and mounts for sensors. Print two of each.
6. Every printed part prints flat, with no supports, and with its load running along the layers.
7. Every module bolts on with 4 socket head screws from outside, into goBILDA threads or block mounts, so no nut hides behind a wall.
8. Every module has one power plug and one signal plug.
9. Any ball-path wall comes off with 2 thumb screws, so a jam clears in under a minute with the shooter installed.
10. Day 1, everyone prints the same tolerance coupon and uses its numbers, not the CAD's.

## Hardest parts to print

The worst parts are the printed gears and the structural plates, and none of them needs to be printed at all. Paths are under `CAD/studies` unless noted. Worst first.

| Part (where) | Why it's hard | Fix |
| --- | --- | --- |
| 140T herringbone yaw ring (`components/Y08/herring.py`, Y06 `YawGear`) | Module 1.5, so about 213 mm across the tips: fills a 220 mm bed with no margin. Herringbones bind if the two halves sit even slightly off axially, and it is drawn with 0.52 mm backlash. Many hours per print, and one bad layer scraps it. | Keep the AndyMark 200T ring and 80T Axon pinion from the current robot. |
| 32T herringbone encoder follower with hex stem (`components/Y08/proto.py`) | Printed teeth plus a 12.52 mm hex bore plus a heat-set pilot whose depth is marked unknown. Three tight fits on one part. | Drop it. Read the HexBore encoder on a stock gear, or add a center index switch. |
| Hood 60T sector arcs and 22T drives (`H` group in R99) | Printed teeth take a knock on every shot, and the servo reads its angle through their lash. | Stock goBILDA gear pair if a ratio fits. If printed: PETG-CF, teeth axis vertical, plus a hard stop at the main shooting angle. |
| One-piece hood cheek with bushing seat (`components/H12/guide12.py`) | A plastic bushing is the bearing. Its bore size depends on the printer, and it wears. | Pocket a 1611-0514-4008 flanged bearing (the CAD already uses 34 of them). Print the cheek flat. |
| R93 saddle and R95 guide (`upper/guide_mount/saddle93.py`) | Modeled at 0.000 mm to the rail, which prints as an interference fit. The keeper bolt has 2.3 mm of plastic to the edge. The guide reaches 100 mm from a 12 mm saddle. | Drop the sliding guide with the size-changing mechanism. If kept: 0.3 mm per side, at least 4 mm of plastic around any bolt. |
| Intake swing arm, 4 mm plate, 122.5 mm long (`foundation/pickcad.py`) | Flat and easy to print, but 4 mm of plastic at that length flexes under the roller load. | 1121 low-side U-channel, 5 hole 144 mm, or a printed arm at 8 mm with a rib. |
| Intake foot plates L and R, 4 mm (`foundation/pickcad.py`) | Printed plate carrying the intake pivot bearing, roughly 90 by 160 mm. | 1116 grid plate or a 1123 pattern plate, with bearings in block mounts. |
| Lower rod brackets D41/D42 (`lower/frame`) | 3D bracket shapes that need supports, one plate 7.7 mm above the floor, 2 mm from the intake foot. | Delete with the size-changing lower bank. |
| Battery shoes K03/K04 (`components/K04_pack/shoes.py`) | Has to be rotated 90 degrees on the bed to avoid a floating fence. Marked fit-check only. | Battery on a flat printed tray, printed fence-up, held by a strap through two block mounts. |
| Powered intake bed fences (`CAD/intake/bed`) | The lower print edge sits 1.4 mm above the tile and the toe lip at 3.5 mm. It will scrape. | Raise every printed edge to at least 6 mm above the floor and chamfer the front. |

Two printed parts are already good print candidates: the flat Grid-Link paddle (`CAD/transfer/grid-link`) and the relieved outlet rails (`CAD/shooter/R102-R103`). Print them flat in PETG with spares.

## Hardest parts to assemble

The assembly problems are hidden screws, shim stacks and modules that share space. Each one below turns a 5-minute job into a teardown.

| Problem (where) | What it costs you | Fix |
| --- | --- | --- |
| Side guard holds 12 screws per side (`components/K04_pack/pull.py`) | Pulling a wheel or reaching the lower brackets means 12 screws out, and the lower brackets are only reachable with the guard off (`lower/frame/README.md`). | Guard on 4 screws, nothing structural behind it. |
| Miter drive corner shim stack (`K` group in R99: pilot shim, crown shim, 12, 8 and 2 mm spacers, two end shims, wheel spacer) | 8 loose shims per corner, 32 on the robot, each one setting gear mesh. One wrong shim and the corner grinds. | Keep the current drive, or a stock goBILDA chassis kit with direct-drive wheels. |
| 18 screw kinds and about 20 spacer sizes (R99 list) | People grab the wrong length, strip plastic, or run out of one size mid-build. Two hex key sizes. | The standard set below: 3 screw lengths, 1 nut, 4 spacer sizes. |
| Axon blocks a straight driver to two hood screws (from the harsh review, `components/H12/render12.py`) | The hood comes apart to service the servo. | Servo mounts from the outside face on 2 screws, with a straight line to every screw. |
| Intake stop screws (`CAD/intake/bed/README.md`) | Driver approaches hit nearby support hardware. | Stop on an exposed face, reachable with the intake installed. |
| Paddle cassette motor (`CAD/transfer/paddle`) | The motor clashes with the left-rear drive in every studied spot, and there is no removal path. | Motor outside the cassette, on a stock motor mount, so the cassette slides out with the motor staying. |
| Saddle keeper bolts (`upper/guide_mount`) | 2.3 mm of plastic to the edge: it splits the first time someone overtightens. | 4 mm minimum to any edge. |
| Modules overlap (`foundation/baseline.json`: intake into chassis, turret ring into chassis, hood feet into turret deck) | Nobody can build a module alone and bolt it on, so the five-person plan fails. | Freeze interface plates on day 2 (Module interfaces, below) with 5 mm air gap between modules. |
| Herringbone gear phase (Y08) | The two helix halves must be timed on assembly. | Spur gears only. |

## goBILDA swaps

Most of the custom structure can come off the team's goBILDA shelf. Check stock before anything is ordered; SKUs marked "in CAD" already appear in the R99 list.

| Printed or custom now | goBILDA replacement | SKU |
| --- | --- | --- |
| Custom chassis inner and guard plates (`K` group) | 1120 U-channel frame, same as most FTC goBILDA bases | 1120 series, for example 11 hole 288 mm |
| Intake swing arm (4 mm printed) | Low-side U-channel, 5 hole 144 mm | 1121 series, family example 1121-0017-0432 |
| Intake foot plates, R94 web and deck tab, frame brackets | Grid plate or pattern plate | 1116-0040-0088 (5 x 11 hole), 1116-0088-0232 (11 x 29 hole), 1123 pattern plates (43 x 48, 72 or 96 mm) |
| Printed bearing seats and shaft supports | Flanged bearing in a block mount | 1611-0514-4008 (in CAD), 1203 block mount, 1205-0001-0003 dual block mount |
| Printed corner brackets | Gusseted angle mounts | 1204-0001-0001, -0002, -0003 |
| Printed motor or sensor towers | Quad block pattern mount | 1201-0043-0005 (1201-0043-0002 in CAD) |
| Printed nut traps behind walls | Thread straight into goBILDA pattern holes, or nylock nut | 2812-0004-0007 (in CAD) |
| Printed spacer stacks on shafts | Stock REX spacers, 4 lengths only | 1516-4008 series (in CAD) |
| Printed yaw ring and 32T follower | AndyMark ring already on the robot, HexBore on a stock gear | am-5200 encoder (in CAD) |

Keep printing: ball guides and fences, the paddle, access covers, the flower ramp profile, sensor and Limelight mounts, cable clips, and any spacer that is easier to print than to stack. Those are where printing beats aluminum: one-off shapes that touch balls and are cheap to replace.

Sources: [1121 low-side channel](https://core-electronics.com.au/catalog/product/view/sku/GB-1121-0017-0432), [1116 grid plate 5 x 11](https://core-electronics.com.au/catalog/product/view/sku/GB-1116-0040-0088), [1116 grid plate 11 x 29](https://core-electronics.com.au/catalog/product/view/sku/gb-1116-0088-0232), [1123 pattern plates](https://www.gobilda.com/pattern-plates), [1204 gusseted mount](https://core-electronics.com.au/catalog/product/view/sku/GB-1204-0001-0002), [1201 quad block](https://core-electronics.com.au/catalog/product/view/sku/GB-1201-0043-0005), [1205 dual block](https://core-electronics.com.au/catalog/product/view/sku/GB-1205-0001-0003), [1203 block mount](https://www.gobilda.com/1203-series-block-mount-1-1-4-pack), [1120 U-channel](https://gobilda.com/1120-series-u-channel-bundle), [M4 socket head](https://core-electronics.com.au/2800-series-zinc-plated-steel-socket-head-screw-m4-x-07mm-12mm-length-25-pack.html.plain.md).

## Team print and hardware rules

Every printed part follows these rules unless its owner writes down why not. They exist so five people's parts fit together the first time.

### Orientation

1. Print flat on the largest face. No supports, ever, unless the part's owner gets a second person to agree.
2. Load runs along the layers, never across them. A bracket that a bolt pulls on prints so the pull is in the plane of the layers.
3. Holes for shafts and bearings point straight up (axis vertical), so they come out round.
4. Gear teeth: axis vertical, so each tooth is a full stack of perimeters.
5. Use 45 degree chamfers on the bed side, not fillets or overhangs. Bridge a hole roof with a sacrificial layer and drill it out.
6. Nothing printed sits lower than 6 mm above the floor.

### Filament by part type

| Part type | Filament | Why |
| --- | --- | --- |
| Ball guides, fences, paddles, access covers, brackets, sensor mounts | PETG | Tough instead of brittle, slides well against balls, doesn't creep in a hot car. The team default. |
| Gears or sector arcs that must be printed, servo adapters, brackets near motors, anything taking shot shock | PETG-CF | Stiff and tough, and holds up to the heat near motors and servos far better than PLA-CF. |
| Stiff parts away from heat and impact: hood side plates, long flat stiffeners, sensor arms | PLA-CF | The stiffest filament the team has, and it prints accurately. But it snaps instead of bending, softens around 55 to 60 C, and slowly creeps under a steady load. Keep it off gears, motor and servo mounts, and anything a bolt clamps hard. |
| Grip pads, bumpers, compliant feeder wheel treads, wire grommets | TPU 95A | Flexes and grips. |
| Fit coupons, jigs, drill guides, mock-ups | PLA | Fast and accurate. Never on the robot: it is brittle and softens in heat. |

Both CF filaments wear out a brass nozzle quickly, so print them only on a printer with a hardened steel nozzle. Dry PETG and PETG-CF before printing gears.

### Slicer baseline

0.4 mm nozzle, 0.2 mm layers, 4 walls, 5 top and bottom layers, 40% gyroid for structural parts, 15% for covers. Walls of at least 4 mm around any bolt hole.

### Inserts or nuts

- **Default:** through-bolt into a goBILDA threaded pattern hole, or a 2812-0004-0007 nylock nut in a hex pocket. Cheap, strong, no special tools.
- **Heat-set M4 inserts:** only on covers and parts you open more than once a match day, where you cannot reach behind. Size the hole from a coupon, not from the insert's data sheet.
- **Never:** printed threads, or screws threaded straight into plastic.

### Standard fastener set

| Use | Part | SKU |
| --- | --- | --- |
| Through one goBILDA wall or a thin printed part | M4 x 8 socket head | 2800-0004-0008 |
| Through a pattern mount or a 6 to 8 mm printed part | M4 x 12 socket head | 2800-0004-0012 |
| Through a channel or a thick printed part | M4 x 20 socket head | 2800-0004-0020 |
| Anywhere a nut goes | M4 nylock nut | 2812-0004-0007 |

All socket head, so one 3 mm hex key does everything. Anything longer than 20 mm becomes a standoff plus a short screw. Each builder gets a labelled bin of these four parts and nothing else.

### Tolerances

These are starting values. Day 1, each printer prints one coupon with every feature below, and the team records the numbers that fit.

| Feature | Start at |
| --- | --- |
| M4 clearance hole | 4.4 mm (same as the CAD) |
| M4 nut pocket | 7.2 mm across flats, 3.4 mm deep |
| 1611-0514-4008 bearing pocket | 14.1 mm, flange face on the bed |
| 8 mm REX shaft through plastic | 8.2 mm hex, test 8.15 and 8.3 |
| Sliding fit | 0.3 mm per side |
| Printed part to printed part | 0.2 mm |
| Ball to any wall in the ball path | 5 mm minimum (the CAD has 2 to 3 mm in many places) |

## Module interfaces

Five modules, each on its own bench, each landing on the drive base with 4 screws and 2 plugs. The drive base owner draws the interface plates on day 2 and nobody changes them after that without telling all five builders.

| Module | Lands on | Screws | Plugs | Builder shows on the bench |
| --- | --- | --- | --- | --- |
| Drive base and electronics board | Floor | (it is the base) | Hub, battery, one plug port per module, labelled | Drives; every port reads a sensor |
| Intake (with the flower ramp as a sub-assembly) | Front cross channel | 4 x M4 x 12 from above | 1 motor, 1 sensor | Picks 20 Pollen and 20 Nectar in a row |
| Transfer (paddle lift cassette) | Center channels, under the turret ring | 4 x M4 x 12 from the side | 1 motor, 1 sensor | Lifts both balls to turret entry 20 times with no jam |
| Turret (ring, deck, Axon, encoder, Limelight) | Ring base plate on 4 standoffs | 4 x M4 x 20 from above | Slip loop or cable chain to 1 connector block | Homes the same every boot, points within 1 degree |
| Shooter and hood | Turret deck | 4 x M4 x 12 from above | 2 motors, 2 servos, through the turret connector block | Hits from 3 distances with both balls |

Rules for every interface:

- Screws land in goBILDA threaded holes or block mounts, so nobody holds a nut behind a wall.
- Two of the four holes are 8 mm locating holes for a standoff or shoulder, so a module drops in the same place every time.
- Every screw has a straight line for a 3 mm hex key from outside the robot, with the other modules installed.
- 5 mm of air between modules in CAD. If two modules need the same space, the drive base owner decides who moves.
- Each module's wiring ends in its plug at a labelled spot on the electronics board. Swapping a module never means re-routing a wire.
- Ball-path walls on each module come off with 2 thumb screws without removing the module.

## Two-week build and print plan

Every module is built and tested on its own bench by Dec 19, using a copy of its interface plate instead of the robot. That lets five people work at once, and it is the same plan as the harsh review's, with the print queue added.

(The two-week build plan chart, Dec 14 to 27, is in the Claude Doc version of this plan.)

On Dec 19 each bench either passes its test from the Module interfaces table or falls back to the current robot's version of that module. The robot still gets bolted together on Dec 20.

### Build order

1. **Dec 14:** everyone prints the tolerance coupon. The drive base owner checks goBILDA stock against the swap list and orders what's missing the same day.
2. **Dec 15:** the drive base owner publishes the five interface plates (hole positions, plug spots, keep-out boxes). Each builder makes an interface jig: a goBILDA grid plate with the same 4 holes, so they never need the robot.
3. **Dec 16 to 19:** drive base and electronics board first, since every plug lands there. The four other modules build and test on their jigs.
4. **Dec 20 to 21:** bolt on in this order: drive base, transfer, intake, turret ring, shooter. Plug in. Check the 18 in box in every pose with a real box.
5. **Dec 22 to 27:** test full cycles, clear staged jams, time a module swap, tune, run autos, then driver practice.

### Print queue

Print in this order, so the riskiest parts come first and the printers are free for reprints once testing starts.

| Days | Print, in order |
| --- | --- |
| Dec 14 | Tolerance coupon on every printer; hood and compression coupon; transfer paddle plus 1 spare |
| Dec 15 | Transfer ball guides; intake fences and guides; flower ramp profile |
| Dec 16 to 17 | Hood cheeks and roller mounts; shooter outlet rails; Limelight and sensor mounts |
| Dec 18 to 19 | Access covers; cable clips; a second copy of every ball-touching part |
| Dec 20 onward | Only reprints of parts that failed in testing |

Printer rules: nothing over about 8 hours, so long prints run overnight and anything bigger is split. Each print gets its part name and revision on a label in the bin it lands in.

Open question: how many printers the team has, and their bed sizes. With fewer than 3, move covers and clips to Dec 20 and print spares while testing.
