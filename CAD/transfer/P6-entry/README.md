# P6 lower handoff: powered bed to stationary paddle (HOLD)

A nominal timing belt bed does not prove it pushes balls into the paddle. The old square paddle asks a centered Pollen to rise 8.14 mm at up to 39.5 degrees. Large Nectar is similar at 7.84 mm and 33.9 degrees. A 15 mm × 3.5 mm bevel on the same printed blade lowers the angle, but still leaves about 8 mm of climb. Raising the bed alone creates a belt-to-paddle collision. Do not release either of those shortcuts.

P6C changes no architecture: bevel the first 15 mm of the single paddle, shift the rear belt axle from X32.5/Z27 to X42.5/Z32, and use two nominal 465 mm 5M loops with 16T pulleys. Center distance is 192.5 mm, giving the front axle X234.740/Z22 (vs X234.938/Z22 before). This keeps the pickup datum nearly unchanged. The single part retains its square blade underside and its original station; the bevel has nominal 1.5 mm thickness at the leading lip, which is not a toughness sign-off.

In the exact local solids, raising without shifting intersects each belt by 92.29 mm³; the raised-and-shifted version clears each by 2.44 mm nominal at the low stop. Baseline clearance was only 1.41 mm.
The one-plane rigid ball calculation gives a 13.1-degree maximum climb, with 3.52 mm rise for Pollen and 3.09 mm for oversized field Nectar. It predicts the belt loses nominal direct support by 1.68 or 1.61 mm just 5 mm after initial paddle contact. **This is not a controlled handoff.** The local solid comparison covers the belt shells and paddle blade only. It does not cover fasteners, fences, retention, side motion, shafts, bearing supports, or torque. The shift changes the independent bed drive's mounting and should not undo the required separation from the reversing paddle. Do not add a loose feeder idler just to fill the gap; model capture and compare an in-stock compliant powered final stage against reshaping the existing bed first.

From CAD/transfer/P6-entry/:

    python paddle_entry.py > paddle_entry.json
    python entry_solids.py

The analytic check is standard-library only. The local STEP check requires the CAD Python dependencies. STEP witnesses are not factory output.
