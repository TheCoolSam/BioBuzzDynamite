# P8 | Mount-first paddle drive layout check (HOLD)

The drive remains unmounted. This check starts with the real short goBILDA 5203-2402-0005 CAD dimensions and the actual 1201-0043-0002 motor mount, not an ideal short cylinder at the cassette. The motor and block are treated as one fixed package. This motor's speed is not selected: gearing, running current, load, retention and stopping need separate checks. The CAD files of the supplier are not in this repository.

## What the check changed

- An initial parallel candidate at X100 / Y64 / Z64 appeared clear relative to the fixed/moving robot hardware in six representative poses. Adding the protected P6 bed and P4 lift ball paths disqualifies it: its long body crosses the live ball corridor. The local exact comparison found 11,453 mm³ of shared volume with the largest actual motor solid alone.
- In the rear/mid bays, the ball-aware package has no certified clearance. Forward/elevated positions yield some candidate package clearances with a useful ≥2 mm bound; for example X228 / Y−80 / Z160 on the −Y output orientation has a 9.74 mm conservative bound for motor and block alone. There is no modeled structural anchor at that point. Every direct timing-loop corridor to either P4 axle still has unresolved intersections of bounding boxes with yaw, chassis or pitch parts, so it is not an accepted mounting location.
- A vertical motor clears the six poses only in several far-forward cells. A vertical output needs a true change of shaft direction. A 5M belt cannot route from that motor straight onto the horizontal P4 shaft. Do not add an unspecified right-angle stage and call it landed.
- Temporarily removing the existing pack/shoes/strap and wire reserves opens 80 rear parallel package poses. That does **not** validate a change: none of the sampled true-size vertical pack positions in this same rear bay cleared the retained fixtures by 2 mm. Reinstate the full battery and access path for any candidate.

## Next decision

Do not rerun the same mount grid. The strongest geometry lever is re-architecting a rear packaging bay with its battery, drive and service plane solved at once, or changing how the paddle drive couples without a long line across the yaw ring. A vertical or diagonal pack still needs a real removable restraint and its wiring. Model one complete bay, using stock rails and few fasteners. Confirm drive pulley tooth engagement, appropriate gear ratio, twist-free cable, swappable cassette and true rear-shaft/bearing clearance, then redo the integrated starting-size check. The P6/P7 intake architecture and P4 are still diagnostic candidates, not build instructions.

Run these checks with the frozen fixture bank; public clone alone cannot replay them. The diagnostic pack-removed table is deliberately a counterfactual, never included in a clearance sign-off. Bounds at six poses are not a full sweep. A zero box gap can be inconclusive; a positive exact sphere intersection is a disqualifier.
