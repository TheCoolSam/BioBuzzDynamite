# Team 9225 RAGNAR V2 fixed paddle candidate — HOLD

This is a CAD envelope and analysis, not a manufacturing file. The fixed cassette elevates one Pollen/Nectar ball vertically to the turret center; the AndyMark bearing/gear/deck are unchanged. Two belt runs share two shafts and one drive location. A cross-paddle transports from underneath. The lift is static with respect to chassis and does not require yaw indexing or size switching. A separate conditional yaw-carried pair turns the path toward the Rhino wheels; it has no proven drive or compliant contact. The STEP and BREP files contain candidate parts only; they are not the original full assembly.

## Evidence and blockers

The exact design uses envelopes for the nominal 16T timing pulley, pitch line belt and motor, not an asserted stock tooth/fastener fit. It checked against every represented original baseline scene member (no name-filter on collisions) at 0/±45/±90/±145 yaw and −20/0/+20 pitch, 1,317 narrowphase comparisons per size for the first position. It does not import Astra's active R98 newer modifications; independent R98 bore screen supports the same concern: usable radial margin falls from R78.73 in Z155.43–200 to R19.149 at Z200–212 due H/Outlet_-1. Existing upper stock and legacy hood parts are included in this candidate's all-body baseline comparison. The fixed cassette belt/pulleys initially clash with battery/strap/shoe; its motor reserve also hits the left-rear drive. See the separate forward variant for fixed shaft-line +12 mm, not a silent change to the XYZ origin.

A Pollen ball on the yaw axis remains at least 6.44 mm short of actual Rhino contact even at Z248, and with its center Z219 needs at least X11.63 mm additional forward translation. Nectar can touch a Rhino from the axis in a vertical band only; contact alone does not prove capture. A separate turret-following 48 mm pair envelope illustrates the needed forward/upward stage, but with a 66 mm gap the nominal Pollen/field Nectar nip is 2.56/12.97 mm per tire, with no load proof. The conditional pair has no clashes with the represented fixed cassette in the sampled poses, but does clash with the original Gray cheeks, Spine, and Tower_L in the sampled baseline scene. It would require replacement structure or geometry changes; no angles were narrowed.

No claim of no-drop over the paddle turnover. Rigid flat paddles are support witnesses only; side guides, drive attachment, belt fastening, debris opening/latch, retained hardware, lower floor intake handoff and yaw receiver drive are unresolved. At the upper shaft tangent Z177, the paddle upper surface is Z179, so centered nominal ball center is near Z214.56/224.97 before turnover. Do not assume the driven receiver can move the ball into +X before the paddle drops away. No assurance of an eighth motor or extra servo. Require a measured common gap or positive capture and maintenance access before selection. No 18-inch recheck of the whole assembled robot; nothing was yet released.

## Replay

In original RAGNAR Build123d fixture environment (setup.sh backed up with original Astra design), from its project root run:
- bash path/to/run.sh path/to/paddle.py
- PADDLE_FORWARD=1 bash path/to/run.sh path/to/paddle.py
- bash path/to/run.sh path/to/receiver.py
- bash path/to/run.sh path/to/receiver_audit.py
- python path/to/contact.py
- bash path/to/run.sh path/to/render.py

Use the dark view for communicating the two inlet heights. The rendered ball stands in for one static pose, not a clearance claim.

**Later comparison:** X−39.5 forward shaft-line keeps the ball on the axis and removes represented battery/strap and pulley housing hits. Across 903 narrowphase pairs per size only the bottom motor reserve intersects K/RL_barrel, K/RL_output and K/Shoe_L. A separate bottom-only exact mesh spot check (low_search.json) found Z65/75 at the original X removes pulley-to-battery collisions but retains motor-to-drive clashes. Z112 positions removed those bottom-envelope clashes only; that is not a full lift design and the inlet would rise about 75 mm. For the forward design, a short offset motor drive outside the tested corridor is next; no geometry or operator access for one yet. The upper capture remains blocked independently.
