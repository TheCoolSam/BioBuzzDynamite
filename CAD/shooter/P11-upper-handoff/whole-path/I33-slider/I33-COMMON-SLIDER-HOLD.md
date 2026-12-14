# I33 common receiver slider: HOLD

Both receiver modes now reuse one rigid saddle geometry per side through 7.5 mm of motion. The fixed bracket mates to actual spine/tower faces, with full plate material at both proposed M4 axes per side and no positive CAD overlap at the landings. These axes are not a released drilling pattern. The two 4 mm pins are envelope placeholders; there is no verified pin joint, physical stop, keeper, actuator, load model or feeder drive yet.

| Measured nominal CAD gap | Minimum |
|---|---:|
| Pollen matched endpoint ball to new parts (10,179 centers) | 5.233 mm |
| Nectar matched endpoint ball to new parts (2,106 centers) | 1.022 mm |
| Sliding saddle to fixed bracket across empty transition | 1.657 mm |
| Pin proxy to bore (no allowance for misalignment) | 0.121 mm |
| Actual bearing to moving guide, synchronous change | **0.615 mm** |
| Actual bearing to moving guide, receiver-first change | **0.639 mm** |

No sampled hard overlap on the represented modes, but 0.615 mm mid-transition is not usable as fabrication margin. Both sequences translate the same two parts along one axis, so a different command order cannot skip their intermediate relative positions. Do not solve this in software or make the brackets yet. Next reshape the guide only in the swept bearing region (or move the bearing slightly axially) and replay residual material, rail seat, both endpoint departure and guide-contact evidence, then fit the keeper and real drive. Check actual pad fasteners, mode stops, tolerance, and tool access independently. This is not an integrated robot or a powered transfer.

## Review assets

- [Dark CAD preview](I33-slider-dark.png) shows the Nectar endpoint.
- [Editable BREP solids](I33-editable-solids-HOLD.tar.gz) contain the custom moving seats and fixed brackets, not third-party parts or manufacturing outputs.
- [Mode-change report](evidence/upper33_motion.json) and [endpoint ball replay](evidence/upper33_ball.json) record the full sampled results for this scope.

The Python studies are preserved with their fixture-dependent imports. To replay them, place the scripts beside the other whole-path studies in the matching CAD workbench. Use its rear-idler runtime modules, the raised R98 assembly, stock CAD, original upper-height evidence and I17/I21 geometry. The public checkout by itself does not supply all those fixtures. The verifier below checks the recorded results and archive rather than rerunning the full assembly.
