# Code changes, Dec 4 2026 (Claude)

Nothing was committed or pushed. These are local changes in `~/StudioProjects/26-27RC`, so `git status` / `git diff` show exactly what changed. The tested files (`TestFinal`, `RedUpAuto`, `CheckmateBot`) are untouched, so you can always fall back to them.

Every change in the code has a comment saying what it **was**, what it is **now**, and **why**.

## New OpModes (Driver Station "Competition" group)

| File | What it is |
|---|---|
| `teleops/MainTeleOp.java` | Competition teleop: `TestFinal`'s intake and catapult + Pedro field-centric drive (capped at 0.85 like `TestFinal`), two drivers, park macro (hold B) and timer, jam detection, catapult release at 1.0 |
| `autos/CompAutoRed.java` | Competition red auto: `RedUpAuto`'s paths, a routine picker (SAFE / TWO / FULL), a time check before each cycle, a hard park deadline, saves its pose for teleop |

## Edits to existing files (small, commented in place)

| File | Was | Now | Why |
|---|---|---|---|
| `robots/RobotBase.java` `clip(float)` | `else { low = bound2; high = bound2; }` | `high = bound1` | Bug: clipped everything to one bound |
| `pedro/Constants.java` | only `savedPose` | adds `savedPoseFromAuto` flag | Teleop only trusts the saved pose if an auto really saved it |
| `teleops/DrivePedro.java` | `fieldCentric(-ly, lx, rx, heading)` | `fieldCentric(-ly, -lx, -rx, heading, -90°)` | In Pedro, + strafe = left and + turn = CCW, and the robot starts facing +y |

## Tuning kit (new, from `TUNING.md`)

`util/logging/CsvLogger.java`, `util/hardware/CatapultController.java`, and `teleops/tuning/` (Catapult, Shot Sweep, Pedro Path Check, AprilTag, Intake Jam). They show up under "Tuning".

## Values still to measure (constants at the top of each file)

| Constant | File | Measure with |
|---|---|---|
| `JAM_CURRENT_AMPS` (5.0 guess) | MainTeleOp | Tune: Intake Jam |
| `PARK_WARNING_SECONDS` (12 guess) | MainTeleOp | Tune: Pedro Path Check, PARK test |
| `PARK_DRIVE_SECONDS` (5 guess), `CYCLE_SECONDS` (9 guess) | CompAutoRed | Time a real run |
| `CATAPULT_RELEASE_TIME` (0.25, from TestFinal) | MainTeleOp | Tune: Catapult |
| `USE_ENCODER_CATAPULT` (false) | MainTeleOp | Turn on after the Catapult Tuner gives `RELEASE_TICKS` |
| `DRIVER_FORWARD_DEG` (90) | MainTeleOp, DrivePedro | If stick-up doesn't drive away from you, change it |

## Test before competition, in this order

1. **DrivePedro** on blocks or on the field: stick up = away from you, stick right = right, right stick right = turns clockwise.
2. **Main TeleOp:** drive, intake (cause a jam, it should back out by itself), catapult A-hold / A-fire, gamepad 1 B park, Y hold to shoot spot.
3. **Comp Auto Red** on SAFE first, then TWO. Watch that it parks every time. Park now goes along the left side (over to x 26.7, then up), like `RedUpAuto` did. Make sure nothing is in that lane.
   - Fire power is now 1.0, so check the catapult fully comes back down before the next shot. If not, raise `RESET_MS` in `CompAutoRed` and `CATAPULT_RELEASE_TIME` in `MainTeleOp`.
4. Run **Comp Auto Red**, then **Main TeleOp**. Telemetry should say it's using the auto's pose.

## How it was checked

- The whole repo compiles in the cloud against your exact libraries (FTC SDK 12.0, Pedro core/revhub 3.0.1, Ivy 1.1.1, Pedro tuning 1.0.0) with no errors.
- A separate review agent read the new files against `TestFinal`/`RedUpAuto` and the Pedro and Ivy sources. Its fixes are applied:
  - Teleop doesn't clear the auto-pose flag on init, so a re-init still has the pose.
  - Drive capped at 0.85 like before.
  - B has to be held to park.
  - Park follows the side lane.
  - Jam detection ignores the motor's start-up spike.
  - The operator gets a rumble after a long 0.9 hold.
- It confirmed the field-centric math by running Pedro's `ManualDrive`.

## Not done (needs the robot or your call)

- No blue auto yet. `CompAutoRed` is red-only, like `RedUpAuto`.
- Hold power is still 0.9 (you said leave it). Teleop warns after 15 s of holding.
- Encoder catapult is built but off until tuned.
- No commit/push. Commit when you've tested it.

## Jerk-on-stop fix (Dec 4, evening)
- NEW `util/drive/SlewRateLimiter.java`: limits how fast drive power can change (separate speed-up/slow-down rates).
- `TestFinal.java` + `MainTeleOp.java`: drive sticks now go through ramps. Was: stick -> motors directly, so letting go
  dropped power to 0 in one loop and BRAKE mode pitched the robot forward. Now: full speed to stop takes ~0.3 s.
  Tunables: `DRIVE_DECEL` (3.0, lower = gentler stop), `DRIVE_ACCEL` (4.0), `TURN_ACCEL`/`TURN_DECEL` (6/5). 100 = ramp off.
- Not changed: autos (Pedro decelerates on its own at path ends).

## Android Studio "Plugin com.android.application 8.13.2 was not found" (Mac only)
- Cause: with Cloudflare WARP on, dl.google.com (Google Maven) answers 404 for every file.
- Fix on this Mac: `~/StudioProjects/ftc-mirror` (local copy of every library the build needs) +
  `~/.gradle/init.d/ftc-mirror.gradle` (adds it as an extra repo). Nothing in the repo changed for this.
- Other team laptops don't need it unless they also run WARP.

## Dec 5: catapult rework + optimized auto (see AUTO_PLAN.md)
- `CatapultController` is now THE catapult (robot.catapultController), used by MainTeleOp and CompAutoRed.
  MODE = TIMED (TestFinal's 0.25 s / 0.9 numbers, but reloads itself) until tuned, then ENCODER (angle release,
  soft start, battery compensation, smooth return, hard brake at release).
- MainTeleOp: gp2 A = one shot (was A hold + A fire + RB drag down). Fire-on-arrival with gp1 Y. Green/red ready light.
- CompAutoRed: shots through the shared catapult, intake while driving, curved paths, FULL routine by default.
- NEW `Tune: Catapult Encoders`: encoder check, 2-point angle calibration, automatic empty release sweep.
- TestFinal and RedUpAuto unchanged. GitHub has 2 newer RedUpAuto commits: git pull to get them.

## Dec 5 (2nd pass): CAD mass model -> smoothness limits, collision-free auto curves
- auto/massmodel.py: field robot CAD (Chassis v0.22) part by part + goBILDA/REV/SWYFT published weights + Delrin plates.
  ~27.6 lb, CG 5.5 in up, ~2.1 in behind the intake-side wheels (battery under the catapult motors, wheelbase 8.7 in).
  Tips toward the intake at ~0.38 g (~147 in/s^2) of acceleration toward the robot's BACK; ~1.2 g the other way.
- Constants.java: maxAccelerationConstraint / maxDecelerationConstraint = 60 in/s^2 (were unlimited).
- MainTeleOp + TestFinal: direction-aware ramp (DirectionalRateLimiter). Toward-back 1.0/s (~60 in/s^2),
  toward-intake 2.5/s, strafe 2.3/s. Was 3.0/s every way (~155 in/s^2, right at the tip point).
- CompAutoRed: cubic curves from auto/pathopt.py. The Dec 5 morning left-flower curves clipped the hive frame leg
  with the real 18x18 footprint; these don't. 22.6 s modeled at 60 in/s^2. Visualizer: auto/CompAutoRed.pp.

## Dec 5 (3rd pass): four autos + alliance-aware teleop (rules checked against Competition Manual TU12)
- NEW autos/AllianceAutoBase.java = the one auto. OpModes: "Red Alliance Up Auto" (CompAutoRed.java), "Red Alliance Down Auto", "Blue Alliance Up Auto",
  "Blue Alliance Down Auto". Blue = red poses rotated 180 deg about the field center. All preselect "Main TeleOp".
- Up = start next to our up cell (tip 1 in ~2 s). Down = start next to our down cell: SOLO (drive around, then same as Up)
  or PARTNER (X in init: shoot into the top cell after the partner's tip 1 at PARTNER_TIP_SECONDS, take the top flower).
- FIXED: field-centric forward was 90 deg; the red ALLIANCE AREA is the LEFT wall, so it's 0 deg (red) / 180 (blue).
  Same fix in DrivePedro. Main TeleOp mirrors shoot/park spots for blue (alliance from the auto, or gp1 X/B in init).

## Dec 5, second pass (battery)
- Intake pauses while the catapult fires/returns/homes (`CheckmateBot.updateIntake()`, `Catapult.isHighCurrent()`), in teleop and auto. Shots get full battery voltage; peaks don't stack.
- Brownout guard in Main TeleOp: under 9.5 V the drive is capped at 60% until 10.5 V for 1 s. No earlier season had one.
- Removed intake jam detection and "Tune: Intake Jam" (the team says the intake never jams). Left trigger still reverses by hand.
- `docs/TUNING.md` rewritten for the current tuners.
