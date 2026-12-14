# RAGNAR V2 transfer A/B — geometry review only

RAGNAR coordinates: yaw is X=Y=0, +X forward; latest modeled deck top is Z155.43 mm and main Rhino axle center is X90/Z248. Pollen diameter 71.12 mm; compare Nectar nominal 91.44 mm and larger field CAD 91.948 mm. Keep the Pollen-down start; do not require the larger ball's deployed pose to be the start pose. No transfer option in this package is approved to print or machine.

- **A, fixed paddle lift:** reduces reliance on squeezing balls of different sizes. Lead candidate only if its lower drive clears hardware and one short powered capture moves the ball toward the Rhinos without losing it at the top. Axial motion alone is insufficient.
- **B, fixed-gap roller stack:** fewer size adjustments than the prior system, but one nominal gap does not prove a working grip under load. The fixed and turning portions cannot be considered as one rigid roller stack. Check the handoff at all yaw angles.
- **Common R98 bore screen:** `bore.json` is an approximate circular clearance screen of mesh geometry at the Pollen-down pose with only the old transfer groups F and R removed. It caps search at radius 80 mm; a capped row is not a measured distance. Ray-free circular column diameters are roughly 127.33 mm at the battery strap near Z42–60, 144.93 mm through the deck near Z148–155.43, and just 38.30 mm at the current outlet near Z200–212. The last number is for a flat-ended round column, **not** the allowed sphere diameter or proof it cannot be routed. It explains why the top needs collaboration with the hood, even when the bare bearing is wide enough.

## Before calling a winner

Use a reproducible same-geometry test for each inlet and outlet, determine whether the drive fits around the battery, run both real balls through the proposed powered stage under load, and demonstrate jam access with the shooter left installed. Confirm both ends of the intended yaw and pitch range. Retake the 18-inch Pollen-down measurements after integrating the chosen path and the missing hardware. The two comparison studies are not replacements for the main assembly.
