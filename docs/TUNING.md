# 14607 Tuning Kit

Five tuning OpModes plus a logger and an analysis script. They collect the numbers the competition code needs. Nothing here changes the competition code: `CheckmateBot`, `TestFinal`, `Constants` and the autos are untouched.

Compiled in the cloud against FTC SDK 12.0.0 and Pedro core/revhub 3.0.2, together with copies of your `CheckmateBot`, `DriveBot`, `MecanumDrive`, `RobotBase` and `Constants`.

## Where the files go

Copy into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`:

| File | Package |
|---|---|
| `util/logging/CsvLogger.java` | writes CSVs to `/sdcard/FIRST/data/14607/` |
| `util/hardware/CatapultController.java` | encoder catapult: home, hold, fire, brake, return |
| `teleops/tuning/CatapultTuner.java` | "Tune: Catapult" |
| `teleops/tuning/ShotSweepLogger.java` | "Tune: Shot Sweep" |
| `teleops/tuning/PedroPathCheck.java` | "Tune: Pedro Path Check" |
| `teleops/tuning/AprilTagTuner.java` | "Tune: AprilTag" |
| `teleops/tuning/IntakeJamTuner.java` | "Tune: Intake Jam" |

`analysis/analyze_tuning.py` stays on a laptop. It needs Python 3.8+ and nothing else.

All of them show up in the Driver Station under the **Tuning** group.

## Order to run them

Do them in this order. Each one depends on the one before.

### 1. Tune: Catapult (robot stays still)
Gives you: `HOLD_POWER`, `RELEASE_TICKS`, `TICKS_PER_ARM_DEGREE`, `BRAKE_POWER`/`BRAKE_TIME`, the real launch speed, and whether 1.0 power clears the rim.

1. **B** homes the catapult. The state should read HOLDING and Travel should be about 0. If homing times out, the arm isn't reaching the bottom stop.
2. **Calibrate angle:** press **left stick button** (FREE, motors coast), lift the arm by hand to exactly horizontal, press **right stick button**. Copy the `TICKS_PER_ARM_DEGREE` it prints into `CatapultController`. Press **left stick button** again, then **B** to re-home. (FREE isn't on Start, because Start+A and Start+B reassign gamepads on the Driver Station.)
3. **Hold power:** load balls and lower HOLD power until the arm just stays down. Keep that plus 0.03. If telemetry ever says HOLD CUT, it's too high.
4. **Release point:** `RELEASE_TICKS` starts low on purpose (80). Fire empty, raise it 10 at a time until the release angle reads about +20 to +40 deg. Watch "Release overshoot". Keep Lead at 1.0 unless overshoot goes negative.
5. **Shots:** fire at 1.0 and record each result (**X** made, **Y** short, **RB** long, **LB** bounced out). Try 2 vs 3 balls (dpad to BALLS_LOADED). Change one setting at a time. Get 5+ shots per setting.

### 2. Tune: Pedro Path Check (needs 5 ft of clear space)
Gives you: whether the existing Pedro tune is good enough, and the park drive time for the park timer.

Put the robot at the auto start (x 56, y 8, facing 90) **before INIT**. Run FORWARD, STRAFE, TURN and SQUARE 3 times each (**A** runs, **B** stops, sticks reposition). Then drive to your farthest shooting spot and run PARK 3 times. Set `PARK_POSE` to your loading zone first.

### 3. Tune: Shot Sweep (needs a field + 2 people)
Gives you: the best shooting spots and the release ticks for each.

Robot at auto start before INIT. Driver: **B** home, dpad picks a spot, **Y** drives there and holds, **A** fires. Second person on gamepad 2 records each shot (**X** made, **Y** short, **B** long, **A** bounced out). 3+ shots per spot. Spots are offsets from `shootPose` in `SampleAutoPathing`.

### 4. Tune: AprilTag
Gives you: exposure, gain and decimation for the EMEET camera, tag noise vs distance, and camera latency.

1. Point at a cell. Lower exposure (**dpad down**) until tags still detect while you shake the robot. Raise gain (**dpad right**) until the preview is bright enough.
2. Try decimation 2 and 3 (bumpers) from your shooting spots. Keep the highest that still detects.
3. **Y** turns on logging. Drive slowly around the shooting area. Stop at 3–4 spots and press **A** at each one.

### 5. Tune: Intake Jam
Gives you: the jam current threshold.

Run empty for 5 s, then feed about 10 balls while holding **B** as each goes through, then cause about 5 jams while holding **A**.

**Field-centric drive in these tools:** stick up drives away from the drivers. That direction is `DRIVER_FORWARD_DEG` (default 90, which is +y and matches the auto start facing 90). If stick up goes the wrong way on your field, change that one number.

## Getting the numbers

```
adb pull /sdcard/FIRST/data/14607/ ./logs
python3 analyze_tuning.py ./logs
```

It prints a report with tables and a **Recommended:** line for each tool. You can also send me the CSVs and I'll run it and write the constants.

## Safety built in

- The catapult never fires unless it has homed and is in HOLDING.
- Every catapult state has a timeout and ends in ERROR (motors off) instead of hanging.
- If both encoders show no movement 0.15 s into a shot, it stops (unplugged encoder).
- The hold power cuts out if current stays over 4 A for 1 s.
- **Back** is the catapult e-stop in every tool that has a catapult.
- On return, the arm only re-zeroes if it stopped within 40 ticks of the old zero, so a jam halfway up can't become the new bottom.
- `RELEASE_TICKS` is capped at `MAX_RELEASE_TICKS` (250). If the arm stalls mid-swing, it brakes immediately instead of pushing into the stop until the timeout.
- Settings are captured when a shot fires, so editing a value mid-swing can't change that shot or mislabel its log row.
- Shot Sweep won't fire while the robot is still moving (over 3 in/s).
- `CsvLogger` never throws, so a full SD card can't crash a test, and it doesn't write to disk during a catapult swing.

## How it was checked

1. Compiled against the real FTC SDK 12.0.0 and Pedro 3.0.2 jars, together with copies of your robot classes. No errors, and no warnings in the new files.
2. A separate review agent read every file against the Pedro and SDK sources. It found 17 issues, all fixed and recompiled. The main ones:
   - Path Check would have crashed on the first press of A.
   - Strafe and turn were inverted in the field-centric drive.
   - An unplugged encoder could slam the arm on every shot.
   - Shot data could be overwritten before it was logged.
3. The analysis script was run on synthetic CSVs whose headers are pulled straight from the Java code, so the column names are guaranteed to match.

Still untested: anything that needs the real robot, such as motor directions, encoder signs and the camera name. The first session should be the Catapult Tuner with the robot on a stand.

## Things I found while building this

1. **SDK 12 changed the AprilTag API.** `AprilTagDetection` no longer has `.id`; it's on `AprilTagSingleDetection`. Last year's `AprilTagWebcam` (`det.id`) won't compile on SDK 12 without that cast. The tuner already does it.
2. **The SDK's BIOBUZZ tag library is empty.** That makes sense, because the cells move when the hive tips, so tags have no fixed field position. The tuner builds its own library (IDs 30–45, 3.25 in) so range and bearing work. Field positions have to come from logged data.
3. **SDK 12 supports AprilTag clusters** (`AprilTagClusterDetection`): one pose solved from all 4 tags in a cell. That's plan item #37. It needs the tag layout within a cell from the manual figure.
4. **The EMEET C960 isn't in the SDK's lens calibration list,** so range is approximate until you calibrate. Fill in `LENS_FX/FY/CX/CY` in `AprilTagTuner` afterward.
5. **Pedro core 3 already has a Kalman `FusionLocalizer`** with timestamped measurements and per-measurement variance. That covers plan items #40–43 (tag fusion, distance weighting, latency compensation) without writing our own filter.
6. **Ivy:** the Ivy jar on Maven Central (1.0.0) targets Pedro 2.x (it uses `PathChain`), but your code calls `follow(follower, Path)`. You must be on a newer Ivy from Pedro's own repo. The tuning OpModes don't use Ivy at all, only `Follower`, so they don't depend on which Ivy version you have.
7. **Your `DrivePedro` test OpMode probably has strafe and turn inverted.** It passes `left_stick_x` and `right_stick_x` to Pedro without negating them, and in Pedro positive strafe is left and positive turn is counterclockwise. It also has no driver-forward offset, so with the robot starting at 90°, stick up drives sideways. Check this on the robot before building the competition teleop on it.
8. **Catapult release precision is limited by loop time.** At full speed the arm moves several degrees per loop, which is why `CatapultController` starts the brake one loop early (`RELEASE_LEAD`) and skips slow current reads while firing.

## HIVE target heights (official, Competition Manual TU12, Figure 9-10)
- UP CELL opening: bottom lip 53.5 in, top lip 65.6 in above the tiles. Cell tilted 30 deg.
- Pivot axis 43.95 in. Cell opening 20 in wide x 14 in tall x 12 in deep.
- NECTAR 3.6 in ball, POLLEN 2.8 in ball. A shot has to pass over the 65.6 in lip with the ball's
  bottom, so the ball center needs ~67.5 in (NECTAR) / ~67 in (POLLEN) at the lip.
- In CatapultTuner, a shot only counts if it clears that lip and drops in.
