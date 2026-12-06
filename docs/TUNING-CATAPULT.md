# Catapult Auto Tuner

Two new files. Nothing existing was changed: `TestFinal` and `RedUpAuto` still run exactly as before.

- `TeamCode/.../mechanisms/Catapult.java`: the one class that runs the catapult (new release logic, hold, homing, logging).
- `TeamCode/.../teleops/tuning/CatapultAutoTuner.java`: TeleOp **"Tune: Catapult AUTO"** (group Tuning).

## Before you run it
- Use a fresh, fully charged battery.
- The cup is empty, the arm area is clear, and the robot is on the floor with about 4 ft of space behind it.
- You need a tape measure, 3 balls, and one person on gamepad1.

## What it does (about 15 minutes, A = go, B = skip a stage)

| Stage | Robot does it alone? | What it finds |
|---|---|---|
| 1 Encoder check | yes | Encoder directions, dead encoder, slipping set screw |
| 2 Home | yes | Bottom stop, zeroes the arm |
| 3 Swing range | yes | Top angle, and whether a hard stop exists (answers the open question) |
| 4 Hold power | yes | The lowest power that holds against the bands (replaces 0.9) |
| 5 Empty shots ×4 | yes (press A per shot) | New release vs today's 0.9 / 0.25 s timer, swing time, and whether the timer cuts the swing short |
| 6 Loaded shots | you load + mark | 3-ball vs 2-ball speed and hit rate, which sets balls per shot |
| 7 Release angle | you load + mark | Only runs if there's no hard stop: best of 3 release angles |
| 8 Distance sweep | Pedro drives, you load + mark | Backs up 3 in per shot, finds the sweet-spot distance band |

**Marking a shot:**
- A = in
- dpad down = short
- dpad up = long
- B = hit the rim or bounced out
- X = don't count it

**Distance sweep setup:**
1. Put the robot at the closest spot you'd ever shoot from, aimed at the up cell.
2. Tape-measure from the catapult pivot to the hive base along the floor.
3. Enter that distance with the dpad (±1 in) or bumpers (±6 in).
4. If the robot needs to move forward instead of backward each step, press X to flip it.

## Results
- `/sdcard/FIRST/catapult_tune.txt`: `Catapult` loads this automatically every time it's created, so there's no copy-paste. Delete the file to go back to the defaults.
- `/sdcard/FIRST/catapult_shots.csv` and `catapult_samples.csv`: every shot, sampled every few ms.

Pull them with:
`adb pull /sdcard/FIRST/catapult_shots.csv` and `adb pull /sdcard/FIRST/catapult_samples.csv`

Share them with the code team to fit the real motor and band model.

The last screen shows a summary. Take a photo of it.

## After tuning
Switching `TestFinal` and the autos over to `Catapult` (`fire()`, `load()`, `home()`, `update()`) is the next step. Do it only after the tuner shows the new release beating the timer.
