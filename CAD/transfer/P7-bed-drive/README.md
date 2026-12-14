# P7 | Dedicated intake bed motion without a ninth motor (HOLD)

The reversing vertical paddle must not also reverse the intake bed. This layout study reuses the existing intake motor at the fixed split pivot to run the two intake-bed belts in one direction. We compared carrying that power down to the front or rear bed axle using a single nominal 5 mm timing loop outside the center ball path. The pivot and front pickup datums are otherwise unchanged.

The belt models are exact solids for the chosen local envelopes, not measured timing teeth. The size labels refer to the two nominal intake postures. Existing guards, structure, mounts and intake hardware are checked as present; an intersection is not waived because the design goal wants the belt there. No moving geometry is removed to report a pass. Keep the independent paddle drive itself on hold.

Run using the frozen CAD fixture bank; see the branch’s R99 dependency note. The neutral CAD study alone is not validation of pivot articulation, wheel/shaft fit, usable tooth engagement, belt tension, motor current, tool access, or a loaded feed. Do not cut either mount or buy a belt on this evidence.

## Result

- Front route at Y ±72 mm and rear route at each sampled Y offset from ±55 to ±98 mm have zero fixture candidates within 2 mm in a conservative bounding-box screen of the complete belt envelope at Pollen-down and nominal Nectar. This is a positive *separation bound* for the listed fixtures; this check does not treat an overlapping box as a collision.
- The two right-side leads (Y+72 front; Y+55 rear) also have no known fixture within 4 mm of the pulley or short shaft-envelope boxes. Both five-solid local models re-imported. The opposite sides are belt-only results.
- Prefer the rear initially: it gives more tested belt planes and the closest 5 mm pitch increment is 475 mm versus the ideal 476.021 mm, a nominal −0.511 mm center change for 16T/16T. The front wants 312.891 mm, so a nominal 315 mm would instead need +1.054 mm center. These are ideal geometric differences, not demonstrated stock availability, actual engagement, speed choices, or permission to move the established intake datums. Resolve the discrepancy without using belt stretch as a tensioner.
- Before release, land the output on a retained bearing and prove the split pivot actually transmits torque at the chosen side. Add the intended belt/pulley to both full travel/sweep extremes with the chosen motor, new P6 rear mechanics and guide. Check minimum clamp access and loaded simultaneous pickup/transport. P7 does not fill P6's powered ball-control gap and does not package the dedicated paddle motor.

Reproducers: run quick.py for the bound and shortlist_boxes.py for the local STEP witnesses. The older bed_drive.py exact-distance loop is retained as source infrastructure; it is not the evidence for the clearance statements above.
