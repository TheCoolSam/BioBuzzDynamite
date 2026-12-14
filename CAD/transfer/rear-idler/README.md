# I06 lower bed and common seat | HOLD

This is a reviewed lower-transfer geometry candidate, not a fabrication release. It retains the interleaved fork, four original 4.4 mm holes and the existing powered bed route. The rear idler is carried by stock threaded posts and a retained REX shaft; the seated ball contacts a common fixed tab and four pads on the relieved paddle. The tab shares the two rear service fasteners. See [candidate hardware](PARTS.csv).

- With the ball centered, both nominal sizes contact at X=0. At ±1 mm lateral offset the predicted rear stop moves to approximately X=−0.50 mm. Nominal centered lift before takeover is 1.55 mm. This is geometry, not proof that the loaded ball will stop, center or lift.
- The fork sweep uses 135 mm stroke and 0.634 mm polygon allowance. It clears represented pulley envelopes by 0.500 mm, shaft by 2.750 mm, fixed tab by 1.240 mm and smooth belts by 1.729 mm. The first two are not tolerance margins suitable for release.
- Four represented underside driver paths clear. The drop-group removal was sampled at 171 poses. Real belt slack, wiring, tolerances and lift hardware are not represented.
- Chain placement at Y ±18 was rejected because the actual links obstruct both centered ball approaches. Wider lanes are unfinished and not included here.
- Five numerical files were reproduced byte for byte in an independent private extraction. This public source snapshot explicitly requires matched stock/fixture inputs; it is not part of the fixture-free repo verification. `bed06.assembly06()` is the local assembly entry; see `reference/dependencies.json` and the [baseline fixture limitations](../../integration/R99/DEPENDENCIES.md).

Do not buy, print or machine from this checkpoint. Confirm the inferred belt length, bearing retention and fit, loaded seating and lift, chain mounts and travel stops, real service access and full yaw handoff before release.
