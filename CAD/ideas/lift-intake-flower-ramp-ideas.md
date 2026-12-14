# Ragnar V2: paddle lift, intake and flower ramp brainstorm

Dec 14, 2026. Ideas only: nothing here is built, tested or decided.

## Short version

- **Paddle lift:** build it from goBILDA 8 mm steel chain with Grid-Link attachment links, and bolt printed PETG paddles to them. One 5203 motor drives the bottom shaft through a short HTD belt, mounted off to the side so it no longer clashes with the drive base. Nothing gets drilled.
- **Intake height:** stop fighting for one exact height. Put one hard metal stop at the Pollen height and let a Nectar ball lift the floating arm by itself. Gravity, plus a little added weight, gives the squeeze on both balls.
- **Flower ramp:** keep the ramp profile. Mount it on a goBILDA four-bar driven by one torque servo, with hard stops at both ends and the linkage resting just past dead center, so neither stowed nor deployed position needs the servo to hold. It stows upright inside the frame, behind the turret's sweep.

Everything here is a brainstorm from the Ragnar V2 CAD on branch cad/ragnar-v2 and the team's current code. Nothing is built or tested. Numbers marked **check** need a real measurement first.

## Paddle lift

The lift is the chassis-fixed paddle elevator that runs up the hollow turret center (rank 1 in the transfer brainstorm). The CAD's open problems are how paddles attach without drilling a belt, where the motor goes (none of the 9 native bottom spots clear the drive base), and how a jam gets cleared without pulling the turret.

### Options, best first

| Rank | How the paddles ride | Good | Risk |
| --- | --- | --- | --- |
| 1 | Two goBILDA 8 mm steel chains, Grid-Link attachment links, printed paddles bolted on | Stock parts, M4 bolts straight into the link, nothing drilled, chain lands on the 8 mm hole grid | Chain needs tensioning, a little noisier |
| 2 | Two 9 mm HTD belts with printed clamps that wrap the belt | Quiet, the team likes HTD | Clamps can creep along the belt; Astra's note says never drill a belt |
| 3 | Printed sprocket "stars" on one shaft that flick balls up a short chute | Very few parts | Only works for a short lift, not 210 mm |

### Rank 1 build: chain and Grid-Link

- **Chain:** goBILDA 8 mm pitch steel chain, cut from bulk with the chain tool 4203-0001-0008. Two loops of **64 links** each (512 mm). On 10T sprockets that puts the shafts **216 mm** apart, which is 27 holes on the 8 mm grid, so no tensioner is needed if the frame is square. **Check** the real height from the lower shaft (CAD X−39.5, Z37) to the top. Each 2 links you add moves the top shaft up 8 mm.
- **Sprockets:** 10T 3307-4008-0010 on 8 mm REX shafts, two per shaft.
- **Attachments:** Grid-Link 3308-0008-0003 (6-pack). It replaces one outer link, installs like a master link, and gives two holes 16 mm apart. Each paddle bolts to one Grid-Link on each chain, so **4 M4 bolts per paddle**. With 4 paddles you need 8 links, so two packs.
- **Paddle spacing:** a paddle every **16 links = 128 mm**. That clears a 92 mm Nectar plus the paddle with room to spare.
- **Speed:** 435 rpm 5203 at 1:1 on a 10T sprocket moves the chain about 0.58 m/s, roughly 4 paddles per second. That is more than the shooter can fire, so a 312 rpm motor is fine too if you want more torque.
- **Paddle shape:** a 50 mm radius cradle, 25 to 30 mm deep, as Astra drew it, about 6 mm thick with two ribs on the back. Print it flat. A 2 mm TPU pad on the cradle face is optional if balls slip.
- **Walls:** the paddles push balls up against a fixed back wall. Make the front wall a separate panel held by two pins or two wing bolts, so a jam clears by pulling the panel, never the turret.

### Driving it

| Rank | Drive | Notes |
| --- | --- | --- |
| 1 | Own 5203 (435 rpm) beside the lift, short HTD belt to the lower shaft | Lift and intake run separately, so you can spit a ball out the front while the lift holds the rest. A 3412-0009-0225 belt on two 16T pulleys puts the motor about 72 mm from the lower shaft. That offset gets it out of the drive base clash. |
| 2 | Share the intake motor with a 225 mm belt to the lift's lower shaft | Saves a motor and a port, which the CAD already sketched. But intake and lift always run together, so no holding balls while reversing the intake. |
| 3 | Motor on the top shaft | Not possible: the top shaft sits inside the turret bore. |

Put the motor's encoder to use: if lift current spikes and the encoder stops, back the chain up a half turn and try again. That clears most soft jams without anyone touching the robot.

### Where the top hands off

Astra's CAD shows a Pollen ball on the lift axis missing the shooter wheels by at least 6.44 mm at the top. The shooter thread owns that fix, but the lift needs one thing from it: something that turns with the turret has to grab the ball before the paddle rolls over the top sprocket.

### Filament for the lift

| Part | Filament | Why |
| --- | --- | --- |
| Paddles, walls, guide rails | PETG | Tough, flexes instead of shattering when a ball hits it, prints easily. Plain PLA chips and cracks under repeated impacts. |
| Bearing plates, motor mount (if not goBILDA) | PETG-CF | Stiff, holds shape under chain and belt load, and handles a warm motor better than PLA. |
| Stiff brackets away from motors and impacts | PLA-CF | Very stiff and accurate. It is the most brittle of the team's filaments, so keep it off anything a ball hits or anything that flexes. |
| Paddle face pads | TPU | Grip on the ball. |
| Drill and assembly jigs | PLA | Fast and cheap, never on the robot. |

Print settings to start from: 4 walls, 40% gyroid infill, 0.2 mm layers, and holes printed undersize then drilled to size.

## Intake height

The CAD intake is a swing arm: pivot at Z136, arm radius 82.5 mm, 48 mm Gecko or Vector tire. The roller center should sit at **Z89.1 for Pollen** (71.12 mm ball) and **Z110.0 for Nectar** (91.44 mm, but the field CAD says 91.948, so **check** a real ball with calipers). That is about 6 mm of squeeze on each. Between the two the arm swings only about 16 degrees.

The height problem has three causes in the CAD. Nothing really sets the low point: stop.json shows the stop touching by 0.00006 mm and clashing if the arm drops half a degree. The arm is a 4 mm printed plate, so it bends and sags under the roller. And the stop's lever is short (about 45 mm), so a small error at the stop becomes a bigger one at the roller.

### Options, best first

| Rank | Idea | How it gets both heights | Main risk |
| --- | --- | --- | --- |
| 1 | Fixed low stop at Pollen height, arm floats up for Nectar | Gravity holds the arm on the stop for Pollen. A Nectar ball lifts the arm by itself. | Grip on Nectar depends only on arm weight, so it must be measured |
| 2 | Servo-turned cam stop with two flats | The servo turns a cam to the Pollen or Nectar stop. The cam rests just past dead center, so the servo only moves it, never holds it. | Code has to know the ball type before it arrives |
| 3 | Arm driven by a servo or motor to a set angle | Full control of both heights | Most parts, most code, and a jammed ball fights the servo |

Rank 1 is the simplest, and it fits "easy to build and repair". It needs no code and no extra port.

### Rank 1 build

- **Make the low stop adjustable.** Put an M4 socket head screw through a nut on the frame, with a second nut to lock it, so the arm lands on the screw head. One turn of the screw moves the stop 0.7 mm. Set it once with a real Pollen ball on the field tile, then lock it. Metal on metal, no printed stop face to wear.
- **Move the stop out to the roller end.** A stop near the roller instead of 45 mm from the pivot cuts the height error at the roller roughly in half.
- **Add an upper stop** about 10 mm above the Nectar height, so a bump can't flip the arm up into the lift or the bed.
- **Make the arm metal.** Swap the 4 mm printed plate for a goBILDA low-side U-channel or two aluminum pattern plates. Tie the left and right arms together with the roller shaft plus one more cross shaft, so both sides land on their stops together.
- **Keep the belt through the pivot** (16T to 16T with the 245 mm belts, as the CAD has it). The roller height then never changes belt tension.
- **Tune grip with weight.** With the intake motor off, measure how hard you have to pull each ball to drag it out from under the roller, using a luggage scale. If Nectar slips, bolt a steel or brass weight near the roller end of the arm. If Pollen is crushed, back the stop screw out a quarter turn.

### The powered bed behind the roller

The CAD's two 485 mm belt loops (16T pulleys, X234.9 to X32.5) leave only about 2 mm of lift reserve for Nectar, and the toe lip at Z3.5 can catch tile seams. Raise the toe lip to about Z8 (**check** against tile seams and the field edge) and give the bed at least 5 mm of extra clearance above a Nectar ball. If the bed keeps fighting the space, a fixed 5 to 7 degree ramp down into the lift bottom does the same job with no belts.

### Filament for the intake

| Part | Filament | Why |
| --- | --- | --- |
| Side guides and ball funnels | PETG | Takes hits from balls and the field wall without cracking. |
| Bearing blocks, stop mounts | PETG-CF | Stiff, holds the stop position. |
| Roller covers, bumper skins | TPU | Grip and impact. |

## Flower ramp

The ramp profile stays exactly as it is. What changes is how it moves, what moves it and where it sits while driving.

**Assumption:** the ramp is used at a FLOWER to collect Pollen (the Dec 12 redesign called it a flower ramp for Pollen). If it is for placing Nectar instead, the mechanism below still works, but the deployed angle changes.

Today the ramp hangs on two flower arms on split pivot stubs that tilt outward. Tilting back over the robot hits the turret, and in the stowed spot the Limelight mount bolts pass about 1 mm from the arms. The V2 CAD doesn't model the ramp or its deploy at all yet.

### What a good deploy needs

- Stowed fully inside the 18 in frame, outside the turret's sweep and away from the Limelight, with no part of the turret able to reach it.
- Two positions only, each held by a hard stop, so the servo never holds load and a hit can't push it out of place.
- One servo, one port, and the ramp module comes off with 4 bolts and 1 plug, separate from the intake (as the CAD README asks).
- No springs or surgical tubing.

### Options, best first

| Rank | Mechanism | Stowed | Deployed | Risk |
| --- | --- | --- | --- | --- |
| 1 | goBILDA four-bar driven by one torque servo, over dead center at both ends | Standing upright against a side or front frame plate | Swings out and down to the working angle | Linkage needs one careful layout in CAD |
| 2 | Single pivot on the frame edge, servo through a 3:1 gear pair, hard stops both ends | Upright against the frame plate | Flips out to the working angle | Swings through a bigger arc and the servo holds the ramp's weight against bumps |
| 3 | Ramp on a short goBILDA linear slide that pushes straight out | Inside the frame | Slid out at a fixed angle | Heaviest and bulkiest, the slide eats frame space |

### Rank 1 build

- **Links:** goBILDA channel or pattern plate pieces, joined with shoulder screws or 8 mm REX shafts in flanged bearings. The ramp bolts to the coupler link, the moving link that carries it.
- **Layout:** pick the four link lengths so the ramp is upright in stow and at its working angle when deployed, without passing through the turret's sweep. A non-parallel four-bar can rotate the ramp about 90 degrees while also moving it outward, which a single pivot can't do in the same space.
- **Dead center at both ends:** at each end the driving crank and its link line up just past straight, against a hard stop. Pushing on the ramp then pushes it harder into the stop instead of back toward the other position, so the servo can go limp once it arrives.
- **Servo:** a goBILDA Dual Mode servo in its torque version (2000-0025-0002), on the side plate, driving the crank directly. **Check** the ramp's weight and lever before committing; if the servo struggles, add a 2:1 gear pair.
- **Hard stops:** M4 screws with lock nuts, same idea as the intake stop, so each position can be adjusted by a quarter turn.
- **Where it lives:** standing upright on the side frame plate, behind the turret's 45 degree sweep and on the side away from the Limelight. **Check** that its stowed envelope stays inside 18 in at the start.

### How it gets driven in code

Two servo positions, stowed and deployed, saved like the other constants. In auto it deploys only at the FLOWER and stows before the robot drives away. In TeleOp one button on driver 2's controller toggles it, and the code stows it automatically whenever the robot drives faster than a set speed, so a forgotten ramp can't hit anything.

### Filament for the ramp

| Part | Filament | Why |
| --- | --- | --- |
| Ramp profile | PETG | Gets hit by balls and the FLOWER; PETG bends instead of cracking. |
| Servo mount, stop mounts | PETG-CF | Stiff and holds the stop position. |
| Ramp tip or lip | TPU | Soft contact with the FLOWER, so the ramp doesn't knock anything loose. |

## Build order and tests

Each of the three is its own module, so three people can build them at once.

| Order | Module | First test, before it goes on the robot |
| --- | --- | --- |
| 1 | Intake arm with screw stops | On a scrap tile: set the Pollen stop, feed 20 Pollen and 20 Nectar by hand with the roller spinning, then pull-test grip with a luggage scale. |
| 2 | Paddle lift on a bench frame | Run 50 balls through at full speed, mixed types. Count jams, then pull the front panel and time a jam clear. Target under 30 seconds with no tools. |
| 3 | Flower ramp four-bar | Cycle it 100 times on the bench, push hard on the ramp in both positions and confirm it doesn't move, then check it stows inside 18 in. |

Things to measure first, because several numbers above depend on them: a real Nectar ball (91.44 or 91.948 mm), the lower-to-top shaft height of the lift, and the weight of the ramp.

### Parts named in this doc

| Part | goBILDA number | Used for |
| --- | --- | --- |
| Grid-Link attachment link (6-pack) | 3308-0008-0003 | Paddle mounts, 2 packs |
| Chain tool | 4203-0001-0008 | Cutting and joining chain |
| 10T sprocket, 8 mm REX | 3307-4008-0010 | Lift shafts, 4 |
| 9 mm HTD belt, 225 mm | 3412-0009-0225 | Lift motor to lower shaft |
| 9 mm HTD belt, 245 mm | 3412-0009-0245 | Intake belt through the pivot (already in CAD) |
| 16T HTD pulley, 8 mm REX | 3417-4008-0016 | Motor and shaft pulleys |
| 24T HTD pulley, 8 mm REX | 3417-4008-0024 | Only for the belt option (rank 2 lift) |
| 9 mm HTD belt, 520 mm | 3412-0009-0520 | Only for the belt option: 24T pulleys 200 mm apart, a paddle every 26 teeth |
| Dual Mode servo, torque | 2000-0025-0002 | Flower ramp |
| 5203 motor | 5203 series, 435 rpm | Lift |

Filament used across all three: PETG for anything a ball or the field hits, PETG-CF for stiff mounts near motors, PLA-CF only for stiff brackets nothing hits, TPU for grip pads, plain PLA for jigs.

## Sources

- [goBILDA Grid-Link for 8 mm pitch steel chain, 6 pack](https://www.gobilda.com/grid-link-for-8mm-pitch-steel-chain-6-pack/)
- [goBILDA 8 mm pitch steel chain, 1 m length](https://www.gobilda.com/8mm-pitch-steel-chain-1-meter-length)
- [goBILDA 8 mm pitch steel chain loop, 58 links](https://www.gobilda.com/8mm-pitch-steel-chain-loop-58-links-464mm-pitch-length)
- [goBILDA 3417 Series 24T HTD pulley, 8 mm REX bore](https://www.gobilda.com/3417-series-5mm-htd-pitch-set-screw-pinion-timing-belt-pulley-8mm-rex-bore-24-tooth)
- [goBILDA 3417 Series 16T HTD pulley, 8 mm REX bore](https://www.gobilda.com/3417-series-5mm-htd-pitch-set-screw-pinion-timing-belt-pulley-8mm-rex-bore-16-tooth/)
- Ragnar V2 CAD, branch cad/ragnar-v2: CAD/README.md, CAD/transfer/paddle, CAD/transfer/drive, CAD/intake/bed (stop.json, BOM.csv)
- Team code on main: TurretConstants.java (flower arms) and the Oct 1 BIOBUZZ audit
