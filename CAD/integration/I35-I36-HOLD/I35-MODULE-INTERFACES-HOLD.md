# RAGNAR V2: module interface audit, not a drilling sheet

Global datum: yaw axis at X0/Y0, floor reference Z0, +X forward, +Y left, +Z up. Dimensions below are nominal mm and must not be machined from this audit. Keep the frame datums stable while changing the module designs. Every module needs a known locating surface, accessible removable fasteners, and a named electrical disconnect if powered.

| Boundary | Known reference in I35 | Independent build gate |
|---|---|---|
| Rear drivetrain / lift motor | I13 plate uses X−95.5, Z34 and 62 landings on a drive bearing bridge | Split this shared load path or freeze one stand-alone removable interface; show belt/pulley and hex-key access with the wheel installed |
| Intake / lower handoff | The intake down datum and rear bed belong to one coordinate frame; I06 has a shallow stop | Guarantee single capture with two stacked balls at full bed speed; no shared fastening into a moving lift part |
| Bed / lift | I10 rear bridge carries both shafts; lift lower and upper at X−31.5, Z37 and 181, chain lanes Y±50 | Show real upper stub mounts, installation, motor/pulley removal and protected stops; prove each side can be serviced without disturbing the bed |
| Lift / rotating receiver | Same world yaw origin, both sizes; nominal reporting rises 133.0 and 128.25 | Keep mechanical clearance across the half-turn and angles; verify the actual dynamic transfer, no-opening Pollen, and a safe loss-of-power state |
| Receiver / tower | I33 root seats at Y±76; provisional two Ø4.4 axes per side at X32, Z213/223 | Make interface ownership unambiguous and prove retained bearings, true guide alignment, positive mode stops, wiring/drive and no dependence on a different builder's loose parts |
| Battery / frame | Forward pack is just a placement; not attached | Vertical or diagonal after anchored cradle, protected disconnect, strain relief and removal with all neighboring structure installed |
| Flower ramp / front frame | Kept separate from intake | Frozen independently after exact recovered widened geometry is installed and clears full pivot travel |
| Electronics & wire routing | No verified complete installation in this scene | Both hubs on inner structure, serviceable battery and turret harness through full travel, verified motor count and power-on index |

This is an interface register for finding gaps and assigning design ownership, not approval to make modules. A cross-group CAD result is not a continuous sweep or a physical test. If a frame interface changes, rerun the common assembly instead of quietly translating the separate studies.
