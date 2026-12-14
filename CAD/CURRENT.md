# RAGNAR V2 | Current build candidates

**No production print or cut release.** These are the candidates to integrate, not five modules already proven to fit together. R99's 841-piece snapshot still includes the rejected R53 drive. Its sizing and yaw runs cannot qualify the new transfer.

| Module | Current candidate | Next gate before release |
|---|---|---|
| Intake and lower feed | [Intake bed](intake/bed/README.md), [P6C entry](transfer/P6-entry/README.md), [P7 rear takeoff](transfer/P7-bed-drive/README.md) | Real pivot drive and tension adjustment, accessible metal stops, floor pickup and positive control into the paddle with both sizes. The [P10 top roller](transfer/P10-lower-roller/README.md) could not release cleanly to the lift. |
| Paddle lift | [P4 straight-return Grid-Link](transfer/grid-link/P3-NOTES.md) | The [P9 package](transfer/P9-coupled-bay/README.md) is rejected as placed: the relocated battery intersects the drive guard at intermediate yaw. Find a battery bay clear of the full sweep, then check its restraint, service and stability. Model retained shaft, stops, end sensing, chain tension and service. No wrapped paddles. |
| Upper feed | [R102/R103](shooter/R102-R103/README.md) | Stock-supported shaft drive, real mode change and continuous capture from P4 to the existing 96 mm Rhinos. See the [P11 transfer check](shooter/P11-upper-handoff/README.md) for tilt and collision evidence. Do not open compression to insert Pollen. |
| Shooter and pitch | [H12 history](integration/R99/RESUME.md) and [R103 evidence](shooter/R102-R103/README.md) | Match actual metal load paths, hard stops and bearings to both ball sizes. Prove loaded hold and repeatability instead of assuming servo torque. |
| Turret and chassis | [R99 reference](integration/R99/RESUME.md), [Y08 follower](studies/components/Y08/proto.py) | Verify hard stops, wire restraint, backlash and a repeatable home. The 4.375 ratio is not a unique absolute turret position at startup. Existing match software is a separate baseline. |

**Provisional motor count:** four drive, one intake/bed, one paddle. With one motor shared by the two Rhinos this uses seven motors; with two separate Rhino motors it uses eight. Those alternatives are not an installed port map. Do not reserve an unbudgeted capture motor or wire an unspecified split. The leads retain both ball sizes and V2's ±145° yaw target. Validate at the eventual implemented range, including ±100° inside it. Do not change legacy code in this branch.

**Integration order:** put a mountable paddle motor and accessible drive in the active reference. Then replace R53 in a new assembly rather than editing away the diagnostic baseline. Recheck Pollen-down sizing with modeled hardware, restraints and harness near their extremes. Check both sizes and full yaw/pitch for powered handoff. Keep the recovered Flower ramp separate. Prove clearing a real-sized Nectar jam without taking off the shooter or turret, then have a teammate assemble and replace a module with the guards installed. Use stock goBILDA load-bearing hardware first; publication does not approve fabrication.

Use `bash verify_local.sh` for the clean-checkout geometry subset. The process does not reconstruct the full robot or expose private source archives. See [fixture dependencies](integration/R99/DEPENDENCIES.md).
