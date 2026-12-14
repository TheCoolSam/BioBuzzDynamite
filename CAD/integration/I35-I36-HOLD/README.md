# I35–I36 integrated review checkpoint: HOLD

This review takes the previous subsystem studies out of isolation. The fixture-backed assembly places 956 instances on a single robot coordinate frame, including the intake, chassis, lift with its phased chains, raised turret, actual game-ball contact wheels, and the current receiver candidate. The battery is a placeholder placement, not an attachment. The exact replacements and missing parts are listed in the recorded audit.

- [Assembly audit](I35-integrated-audit.json): 42 named pose checks. Nearest moving lift part to the rotating deck was 0.968 mm in Nectar. This is not a complete collision or tolerance check.
- [Both ball paths](I36-coupled-ball.json): 53,703 rigid ball centers over 117 yaw samples and three pitch poses per size, with the installed-model fork, beam, chain, receiver and hood included or screened by bounds. No modeled hard penetration beyond the 0.05 mm triage threshold; minimum nominal clearances 0.883 mm for Pollen and 0.951 mm for Nectar. This is the top departure only, not a measurement of powered feeding, friction or stop repeatability. Intended tire compression is measured separately.
- [Guide clearance](upper34_guide_sweep.json): the small trim preserves the measured rail seat and keeps 2.000 mm minimum clearance to the positive-side bearing in its local sweep. No claim about stiffness or the final tolerance stack.
- [Module interface register](I35-MODULE-INTERFACES-HOLD.md): shared boundaries and unresolved design ownership; **not** a drilling pattern.

The represented Pollen-down, zero-yaw starting pose measures 448.886 × 434.360 × 422.851 mm, but battery restraint, harness, Flower ramp deployment and other hardware are missing. This is not an inspection sizing result.

The two paired scripts are the editable fixture-backed studies, not a clean-clone full robot generator. To reproduce the native CAD, restore matching chassis/hood/receiver and rear-idler stock fixtures and the declared I22 mesh and I34 guide inputs. The local verifier here checks scope and results of the recorded runs only. Do not print or machine from this checkpoint.
