# Checkmate tuning: what to run, in order

Everything shows up on the Driver Hub. Tuned numbers either save to the hub by themselves
(catapult) or go into the file named in each step. Use a full battery for every step.

| # | Run | What it does | What it fixes | Numbers go to |
|---|---|---|---|---|
| 1 | Test: **Motor Direction Test** | Spins each motor alone | Wrong directions (every later step would be wrong) | `robots/CheckmateBot`, `pedro/Constants` |
| 2 | Pedro tuners: **Mecanum → Pinpoint → Foresight → Tests** | Measures motors, odometry offsets, top speeds, decelerations | Paths overshooting, drifting, curving wrong | `pedro/Constants` (keep the two `60.0` accel limits: anti-tip) |
| 3 | **Tune: Catapult AUTO** | Encoder directions, swing range, top stop, lowest hold power, release angle, timer vs encoder | Battery drain (hold ~15 A → ~2 A), motor heat, shot consistency as the battery drops | Saves `/sdcard/FIRST/catapult_tune.txt` itself; see `TUNING-CATAPULT.md` |
| 4 | **Main TeleOp**, intake power test | Try `INTAKE_POWER` 0.5 / 0.6 / 0.7 | Battery used by the intake | `teleops/MainTeleOp` |
| 5 | **Tune: Pedro Path Check** | Times SHOOT and PARK drives, checks arrival accuracy | End-of-match park rumble coming too late | `PARK_WARNING_SECONDS` in `MainTeleOp` = park time + 2 s |
| 6 | Drift test in **Main TeleOp** | Drive hard 2 min, press Y, measure the miss from the taped spot | Decides whether a camera is worth adding (under ~1 in / 2° = no) | share with the code team |
| 7 | All 4 **Alliance Autos** on a field | Real paths near the hive legs and walls | Path clearance; watch **Blue Down's** start closest | `autos/AllianceAutoBase` |

## Protections already in the code
- Catapult: won't fire until homed; jam (arm doesn't move) → ERROR; stall over 8 A for 1.5 s → lowers hold power; left/right encoders disagree → flagged; every state times out instead of hanging. Back = catapult e-stop in teleop.
- Intake pauses while the catapult fires, returns or homes, so the peaks don't stack (`CheckmateBot.PAUSE_INTAKE_WHILE_CATAPULT_BUSY`).
- Brownout guard: battery under 9.5 V caps the drive at 60% until it's back above 10.5 V for 1 s (`MainTeleOp.BROWNOUT_*`).
- Anti-tip: drive ramps in teleop (slower toward the intake side) and 60 in/s² accel/decel in Pedro.
- Untuned catapult = the old TestFinal shot (0.9 for 0.25 s), so the robot is never worse before step 3.

## HIVE target heights (official, Competition Manual TU12, Figure 9-10)
- UP CELL opening: bottom lip 53.5 in, top lip 65.6 in above the tiles. Cell tilted 30°.
- Pivot axis 43.95 in. Cell opening 20 in wide × 14 in tall × 12 in deep.
- NECTAR 3.6 in ball, POLLEN 2.8 in ball. To pass over the 65.6 in lip, the ball's center needs ~67.5 in (NECTAR) / ~67 in (POLLEN) at the lip.

## If a camera gets added later
- Tags are 36h11, IDs 30–45, 3.25 in, four per CELL on its bottom face (manual 9.9). They move when the hive tips, so the SDK's BIOBUZZ tag library has no field positions.
- SDK 12: the tag ID is on `AprilTagSingleDetection`, not `AprilTagDetection`; `AprilTagClusterDetection` solves one pose from all 4 tags in a cell.
- Pedro 3 already has a Kalman `FusionLocalizer` for blending tag poses into odometry.
- A Limelight 3A does the tag math on its own processor and keeps the Control Hub loop fast.
