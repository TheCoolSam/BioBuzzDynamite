# Lower lift drive packaging | I09 | HOLD

The earlier Y58 belt plane is too close to the widened chain lanes to reuse without a fresh design. I09 locates two actual goBILDA 16T pulleys, the actual short 5203 motor, a 168 mm REX cross-shaft and a smooth 9 mm loop envelope. A 170 mm pitch-length, 5 mm pitch, 9 mm wide belt is listed by [the maker](https://www.zzr-parts.com/timing-belt/htd/5m-neoprene/); team stock and immediate availability aren't verified. Equal pulleys give 45 mm nominal shaft spacing. This checks geometry, not motor speed, torque, or loaded tension.

- Lead: Y70 belt plane, new lower lift axle X−31.5/Z37, motor X−75.135/Z48. The motor-face candidate near Y52.5 has 12.144 mm to the nearest represented fixed part without its mount. The smooth loop is 4.250 mm from the closest fixed part and at least 3.358 mm from the sampled lower moving hardware.
- The study measured the exact-part meshes and a smooth loop at seven lower-lift positions (0/2/4/6/8/12/24 mm). It uses the retained chassis and I06 idler. It does not check full yaw, dynamic clearance, manufacturing or load.
- Do not add separate duplicate lower bearing blocks: three outboard positions ran into I06's existing idler blocks or posts. The nominal hole cylinders fit inside the existing yaw-base material, but that does not solve the duplicate-block interference. Test a shared support and real hardware before any release.
- An unchanged shaft or catalog part is not permission to fabricate the whole robot. Shaft engagement, real motor grounding and tension adjustment, retention, service, wiring, upper stub supports, all-angle handoff, hard stops, sizing and physical qualification remain open.

The companion numerical checker is an offline consistency test, not a standalone CAD rebuild. The native scripts require the matching retained frame, I06 source, exact OEM references, and mesh/CAD environment.
