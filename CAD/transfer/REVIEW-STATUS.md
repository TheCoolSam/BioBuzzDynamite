# RAGNAR V2 transfer — current review scope

A chassis-fixed **paddle lift** is the lead; the fixed-gap opposed roller test is retained as a failed comparison. These are engineering witnesses, not fabrication CAD.

- [Paddle evidence](paddle/README.md): moving the shaft line 12 mm forward with a centered ball removed represented battery and strap hits. Pollen pushed straight up the axis misses the Rhinos by 6.44 mm at axle height. A short yaw-following final capture must take over before the paddle turns.
- [Offset drive checks](drive/native.json): preliminary envelope checks passed, but nine representative locations clash with actual OEM motor geometry. The motor mount and moving paddle attachment are still unresolved. Use team-stock goBILDA supports, shafts, bearings and M4 hardware first. Do not drill a timing belt to attach the paddles. See [assembly and repair gates](drive/SERVICE-GATES.md).
- [Roller witness](rollers/README.md): the straight fixed-gap trial hits the inner ring and lacks shared Pollen contact through the deck.
- [R99 integrated checkpoint](../integration/R99/RESUME.md): both-size yaw samples, rigid-pulley interference that rejects R53, and updated Pollen-down sizing. The full integrated rebuild still needs external fixture data; see [dependencies](../integration/R99/DEPENDENCIES.md).

## New checkpoints after the A/B comparison

- [Grid-Link paddle](grid-link/README.md): two goBILDA steel chain attachment links and a replaceable paddle have a local exact-fit witness. Nominal stock links and sprocket are modeled. Check actual screw geometry, neighboring links, retention and the full mechanism; these are not print files. Real motor package still blocks the studied locations. Do not assume the team owns the chain links.
- [Powered intake bed](../intake/bed/README.md): preserves the existing wide roller and actual low stop. The compact powered bed has nominal Nectar lift reserve of about 2 mm. Floor snags, final paddle catch and mount/access still need validation.
- [Shooter capture study](../shooter/R102-R103/README.md): exact capture roller hardware and relieved outlets are new. Mount candidates failed and the existing positive-control gap at the upper pitch extreme remains. Clearance alone is not proof that a ball is held through the transition.

## Latest: why the paddle should reverse before wrapping

The [P4 comparison](grid-link/P3-NOTES.md) models stock loop lengths, verifies receiver hits during continuous turnover, and presents a straight-return single-paddle alternative. This is still a HOLD witness with motor, capture and stops unresolved.

## Direct flywheel comparison

The [P5 check](../shooter/P5-direct/README.md) screens exact 96 and 120 mm Rhino wheels against the present paddle stroke and shooter. The 120 mm swap hits pitch hardware and gives little Pollen margin. Moving the 96 mm pair rearward shifts the hard problem to the stock mounting and both-size compression. Neither is a build release.

## Intake exit to paddle

[P6 lower entry](P6-entry/README.md) found a steep square edge. A beveled paddle with a raised and shifted rear belt axle reduces the entry to 13.1 degrees and clears the local belt solids, but does not hold the ball under power as it leaves the bed. Not ready to fabricate.

## Keep the intake bed independent of the paddle

[P7 drive-routing comparison](P7-bed-drive/README.md) tests taking power from the fixed intake pivot to either bed axle so the paddle can reverse without reversing the intake. No route is assigned a build release.

## Reproduce local geometry without the fixture bank

From CAD/ in Python 3.11 or 3.12, install requirements.txt and run:

    python transfer/paddle/paddle_geometry.py
    PADDLE_FORWARD=1 python transfer/paddle/paddle_geometry.py
    python transfer/rollers/envelope.py

These generate and read back STEP witnesses, not loaded feed tests. Full fixture-based checks are not portable from a bare clone.

## What to review next

Find a stock-heavy offset drive that clears the full drive base, belt loop, battery and yaw base. Prove how the paddle attaches and gets around both pulleys. Make the cassette removable with the shooter and guards still installed (target: four accessible bolts and one plug), and demonstrate extracting Nectar and replacing a paddle without disturbing phase. Prove controlled capture before turnover in both shooter configurations and across usable yaw and pitch.
