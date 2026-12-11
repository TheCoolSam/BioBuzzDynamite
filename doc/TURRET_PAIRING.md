# Turret angle at power-up: Axon + HexBore pairing

Written Dec 9, 2026. **Not tested on the robot.** Desktop tests: `test/TurretPairingScenarios.java`.

> **Dec 11, 2026: not used on Ragnar.** The Axon's feedback port does not work, so the turret now counts turns on the
> HexBore itself (`turretAbsEncoder`, about 4:1, a wrap every 90 deg) and the Axon wire (`turretFeedback`) is never
> read (`TurretSetup.HEXBORE_ONLY`). With one sensor there is nothing to pair, so pairing stays off and Setup 4d says
> "NOT USED". The turret works like the Axon setup did: turret on its centre mark at INIT, confirm, and the code
> counts the wraps from there. A turret setup file measured on the Axon wire is reset when read, so Setup 4b must be
> run again (BAND, DIRECTION, ZERO, RATIO about 4.0; neutral and limits are kept). Tests:
> `test/HexBoreTurretScenarios.java`.

## What it does

The turret Axon's feedback wire repeats every 144 deg of turret (80T pinion on the 200T ring = 2.5:1), so today
the code needs the turret on its centre mark and Triangle at INIT. The AndyMark HexBore Absolute Encoder (am-5200)
repeats every 360/R deg (R = encoder turns per turret turn, Sam's estimate 4, so every 90 deg). Together they only
repeat every 720 deg, so inside the turret's travel exactly one angle fits both readings. With the pairing on, the
match code finds that angle at INIT by itself (no centre mark) once the turret has been still for about 0.25 s.

It is **OFF by default**. Off = exactly today's behaviour.

## Ratio check (Axon 2.5:1)

The Axon ratio is a saved setting (`axon.ratio` in `biobuzz_turret_setup.txt`, default 2.5; also
`TurretHardwareConfig.SERVO_TURNS_PER_TURRET_TURN = 200/80`). Nothing in the code uses 4:1. If Setup 4b's ratio step
saved a measured number, check that the file says about 2.5.

## Which encoder ratios work

Closest wrong angle that also fits, over 280 deg of search (the tolerance is 4 deg, so it needs 14 deg or more):

| Encoder turns per turret turn | 1 | 1.5 | 2 | 3 | 3.5 | 3.75 | **4** | 4.5 | 5 | 6 | 7.5 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Closest wrong fit, deg | 144 | 96 | 36 | 24 | 41 | 48 | **36** | 16 | 0 | 24 | 0 |

5 and 7.5 (2x and 3x the Axon) can never work. 4 has a wide margin. The code checks this from the saved settings and
refuses to use a pair that cannot be unique.

## When it does NOT trust the answer (falls back to centre mark + Triangle, with a telemetry warning)

- pairing on but not verified in Setup 4d, or any setting missing;
- the ratios cannot separate the candidates over the travel;
- the encoder reads at its wrap point, 0 V or outside its band (unplugged or shorted);
- the two sensors disagree by more than 4 deg (slipped gear, wrong zero), or a second angle also fits;
- the turret is moving, or the answer jumps around.

During the match it keeps comparing the counted angle with the pair. A disagreement over 8 deg for 0.4 s (over
25 deg for 0.1 s) stops the turret until a hand confirm (Create + D-pad left with the turret on its mark). After a hand
confirm, that run uses today's behaviour.

## What Sam needs to do (Setup 4d: Turret Pairing)

1. Robot configuration: the HexBore's **analog** output on a Control Hub analog port, as an Analog Input named
   `turretAbsEncoder` (separate from the Axon's wire). Its power and ground on the same port.
2. Setup 4b must already be done for "Axon CR + 4th wire".
3. Setup 4d, robot on blocks:
   - CENTRE: turret on its centre mark, Cross.
   - BAND: jog with D-pad left/right until the encoder reading wraps once, Cross. This measures the voltage span
     (spec about 0 to 1 V).
   - RATIO: Cross, jog 60+ deg, Cross. Shows the measured ratio and direction. D-pad up/down fine-tunes by 0.01 if
     you know the gear teeth (for example 4.00).
   - VERIFY: Cross, jog across at least 180 deg, Cross. Passes only if every reading gave one answer within 4 deg of
     the Axon count.
   - SWITCH: hold Triangle 1 s for ON. Options saves.
4. Test: power-cycle with the turret off-centre (say 60 deg left). INIT should show "angle found by the Axon + encoder
   pair: +60" and no centre prompt. Repeat at a few angles both sides, and once with the encoder unplugged (it must
   ask for the centre mark).
