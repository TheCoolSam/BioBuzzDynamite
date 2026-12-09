# Ball counter and ball hold (Setup 7b)

Both are OFF until you turn them on in **Setup 7b: Ball Counter**. With them off, the robot behaves exactly as before, and the manual count (Options + D-pad up/down on either gamepad) still works.

## What it does

- **Counter.** Each ball grabbed by the intake slows the roller for a moment. The robot counts one ball per slow-down while R2 (or the Cross latch) is collecting.
  - A long slow-down is a stall, not a ball. Two slow-downs within 0.2 s count once.
  - The count never goes above 4 (G407) or below 0.
- **Colour sensor check.** If a ball shows up at the stage that was never counted, it is added.
- **From auto.** If auto never ran its intake, TeleOp starts from auto's preload count. Otherwise the count starts unknown until a driver sets it with Options + D-pad.
- **Slow hold.** When the intake is otherwise stopped, it turns inward slowly (default 15 % of the Setup 7 intake power) so balls don't roll back out. It only runs when the count is known and is 1, 2 or 3.
  - At 4, or with an unknown count, it never pulls in. The motor brake holds the balls instead.
  - It is off while shooting, while L2 reverses and during the e-stop. L2 always wins.
- **Brake.** Intake, transfer and feeder were already set to brake at zero power in TeleOp and auto, so nothing changed there.

## Which motor

Use the **intake**. It only runs forward while you collect, each ball passes it once, and its speed has the most room to dip. The transfer also moves balls during shots and holds them against the stage, so it sees dips that aren't new balls. Setup 7b lets you try the transfer if the intake's dips turn out too small.

## Setup (about 5 minutes)

1. Plug the intake motor's encoder cable into the hub, in the encoder port next to its power port.
2. Run **Setup 7b: Ball Counter**. The Speed line must read above 0 while R1 is held. If it stays at 0, check the cable.
3. **Square**, then hold R1 for 2+ seconds with **no balls**. This records the roller's normal wobble.
4. **Cross**, then hold R1 and feed **at least 3 balls one at a time**, about a second apart. The dip count on screen should match the balls fed. Press L2 to empty the robot afterwards.
5. **Triangle** shows the suggestion. "OK" means ball dips are clearly bigger than the wobble. "NOT YET … try the other motor" means they aren't.
6. **Options** saves. The counter is only switched on when the suggestion passed. **Create + Options** saves with it off.
7. Slow hold, if you want it: **Create + Cross** turns it on or off. **Create + D-pad up/down** sets the power (5 to 30 %). **Hold L1** tries that power on the intake alone. Save with Options.

## Things that can go wrong

- **An extra ball.** If the count is too low, the slow hold could pull in a 5th ball near the intake. That's why it only runs with a known count below 4. Check the count on the driver station, and fix it with Options + D-pad.
- **Stalled roller.** While holding, the intake pushes the balls against the stopped transfer, so the roller may sit stalled at low power. That's fine at 15 %, but watch for heat in a long match. Turn the power down if the motor gets warm.
- **Missed or extra counts.** Balls bumping each other or fed very fast (under 0.2 s apart) can be missed or merged. The colour sensor check catches some misses. The 4 cap stops runaway counts.
- **Encoder cable unplugged.** Nothing is counted, and the screen shows 0 speed.
- **Mechanical option.** A one-way zip-tie curtain at the intake mouth holds balls without any code. Check that L2 still pushes balls out through it.

Not tested on the robot yet. Desktop tests: test/BallCounterScenarios.java.
