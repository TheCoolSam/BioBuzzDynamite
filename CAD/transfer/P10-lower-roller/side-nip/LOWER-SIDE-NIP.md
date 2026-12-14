# Lower bed-to-lift side nip comparison (HOLD)

Tested a pair of vertical-axis side rollers as an alternative to the P10 floating top roller. The rollers are intended to pull the two game pieces onto the P4 paddle and release as it rises, without a mechanism having to swing up into the turret.

- The rigid-cylinder comparison found no setting that keeps both pieces in the chosen 1.5–6.0 mm nominal overlap band from the end of the bed to the center of the paddle with a common fixed roller position. It sampled 32, 48 and 72 mm diameters in front of the lift while keeping the modeled tire at least 2 mm outside the paddle width.
- Centered paths can pass with size-dependent settings. With the 48 × 16 mm stock tire envelope at X18 and Z72, the pair's centerlines move from Y ±55 mm for Pollen to ±61.75 mm for Nectar. By switching height instead of width, the tested 48 mm lead at Y ±55 mm needs 12.5 mm vertical travel. The centered adjustable 48 mm example has 1.54 mm minimum Pollen contact overlap; at ±1.0 mm ball wander the far-side minimum drops to 0.59 mm.
- The plain Ø48 × 16 mm wheel envelope had no fixture-box neighbors within 2 mm at the centered, yaw-zero stations screened. This was broad phase only; it omits drive mounts and full yaw and does not rescue the sensitivity result.
- At only ±1 mm ball-center wander, neither tested adjustment style passed the same overlap band at all positions. For width adjustment, reducing the required approach overlap from 3 mm before first paddle contact to 1 or 0 mm before contact did not recover a passing pair. The assumed overlap band is not a validated rubber-force spec, but this is too sensitive to justify a new selector or drive on the current evidence.

Keep the existing build on hold. Do not add a size actuator solely to rescue this candidate. The next lower-feed attempt should use a bed-driven transition tied to the existing rear bed axle or narrower paddle support, then recheck the P6 bed with the P4 Grid-Link mounting footprint. A wheel or contact chart is not loaded feed evidence.

The analytic scripts can rerun standalone with Python and NumPy. The fixture-only studies require the original CAD bank; no vendor geometry is included. No production fabrication is approved.
