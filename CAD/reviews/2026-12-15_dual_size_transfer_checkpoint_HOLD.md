# RAGNAR V2 checkpoint: dual-size lower transfer — HOLD

December 15, 2026. Review checkpoint only. No robot, standalone bench assembly, print, or machine-file release. This is the dual-size design, not the Pollen-only variant. The prior integrated CAD and round-three review remain unchanged.

## What was checked

- **B64, catalog belt and queue.** With the modeled ZZR 530-5M-9 belt web and goBILDA 3417-4008-0016 flanged pulleys, first hard contact at the rear starts 0.533 mm early for Pollen and 0.483 mm early for Nectar. All 1,444 geometrically screened stationary follower-ball cases failed the clearance criterion. Do not rely on the waiting ball drifting backward by itself. The independent B64 replay reproduced the report byte-for-byte.
- **B65, belt support radius sensitivity.** Over 18 rigid-ball cases (both sizes, rear and front stations, up to 1 mm lateral ball offset and 0.5 mm symmetric track shift), the worst clearance at the inherited effective radius of 14.415 mm was 0.035 mm. A 14.690 mm radius was needed for an illustrative 0.30 mm worst-case nominal gap. This is not a belt spec, a measured fit, or a manufacturing tolerance.
- **B66, moving the pulley pairs does not rescue this belt.** Each row is the worst of 18 cases across both ball sizes and the two evaluated stations. Negative means interference. Track shift was evaluated separately from pulley-center shift.

| Pulley shift per side, mm (positive = outward) | Worst flange gap, mm |
|---:|---:|
| −6 | −0.469 |
| −4 | −0.541 |
| −2 | −0.613 |
| 0 | −0.685 |
| +2 | −0.757 |
| +4 | −0.852 |
| +6 | −0.955 |

In all seven layouts, the worst case was centered Pollen with both tracks displaced 0.5 mm outward. This is a rigid geometry result, not a belt tracking, force, jam, or durability test. Reject the spacing-only fix. The unchanged public assembly should not be interpreted as incorporating the private bench investigations or being able to regenerate them.

## Release gates

1. **Lower gate and actuation:** verify the real servo/coupler and physical keepers, then demonstrate controlled single-ball feeding with a second ball waiting in all four orderings. Guard and demonstrate power-off jam access without major disassembly.
2. **REV Color Sensor V3:** a bracket candidate exists in CAD, but the connector conflicts with a screw in the bench layout. Fix extraction and verify real illumination/classification. Keep presence sensing separate until hardware proves otherwise.
3. **Full robot:** verify battery retention and withdrawal, wiring and guards with the actual hubs, and installed jam access. Recheck the full start envelope, rotating handoff and powered loaded feeding with the complete hardware stack. Bench-only clearance cannot close those gates.

No stock hardware modification or parts order is recommended on this evidence.
