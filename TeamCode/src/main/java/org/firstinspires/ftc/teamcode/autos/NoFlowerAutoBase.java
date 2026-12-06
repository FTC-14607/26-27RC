package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Catapult;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;

import java.util.ArrayList;
import java.util.List;

/**
 * NO-FLOWER autos (Dec 5 2026). Same four start spots as the Alliance Autos, but the robot never takes
 * POLLEN out of a FLOWER. Use these when the intake can't pull from a FLOWER's bottom opening. The
 * original Alliance Autos (AllianceAutoBase) are unchanged and still on the Driver Hub.
 *
 * What a robot can get without FLOWERS (Competition Manual TU12, 10.3.1 / 10.3.4):
 *   4 preloaded POLLEN + the 4 POLLEN in our GARDEN (bottom-left corner for red) = 8.
 *   Tip 1 needs 3 POLLEN (the up cell starts with 3 NECTAR). The other cell then needs 8 for tip 2,
 *   so ONE robot can't do tip 2 alone; with the partner's 4 preload it can (4 + 4 = 8).
 *   AUTO points: LEAVE 3, TIP 20 each, PARK 5 (10.5, Table 10-2). POLLEN itself scores nothing in AUTO,
 *   but POLLEN left in the up cell carries into TELEOP toward the next tip (and 2 pts each at the end).
 *
 * Routes (red coordinates; blue = rotated 180 deg about the field center):
 *   UP solo:          start -> S1 shoot (TIP 1) -> strafe left + turn 180 -> straight into GARDEN -> S2 shoot -> PARK (~15 s)
 *   UP leave garden:  start -> S1 shoot (TIP 1) -> PARK  (partner takes the GARDEN)         (~5.5 s)
 *   DOWN solo:        start FACING THE HIVE -> S1 shoot (TIP 1) -> strafe + turn -> GARDEN -> S2 shoot -> PARK (~18 s)
 *   DOWN partner:     start -> S2, wait for the partner's TIP 1, shoot preload -> GARDEN -> S2 shoot -> PARK
 *                     (our 4 + 4 = 8 = TIP 2 if every ball goes in)                        (~17.5 s)
 *
 * Catapult capacity: if Catapult.BALLS_PER_SHOT is under 4, one preload ball is still in the robot after
 * the first shot. Picking up 4 more would be 5 controlled = G407. So the auto fires that leftover into
 * the top cell at S2 BEFORE going to the GARDEN, and fires twice at S2 after the GARDEN. That's automatic.
 *
 * The spare time (8-18 s) is spent on accuracy and pickup, not more driving:
 *   - every shot waits until the robot has stopped (SETTLE_SPEED), max SETTLE_MAX_MS;
 *   - the GARDEN pickup sweeps: dwell, back out, slide 4 in sideways, push in again, dwell.
 *
 * Paths: tools/auto/safepaths.py. Checked with the exact 18x18 footprint at 500 points per leg:
 *   >= 3.9 in from the hive frame leg, never under our hive (G409 / falling balls), >= 1.9 in from the
 *   FLOWERS (assumed 5 in deep: the manual text doesn't give it), >= 1.5 in inside our half (G402),
 *   and safe for BOTH spin directions on the 180 deg turns. 60 in/s^2 accel/brake (anti-tip).
 *   Visualizer files: tools/auto/NoFlower_*.pp.
 *
 * INIT (gamepad 1): dpad left/right  start delay,  (no routine picker: always the full route)
 *   X (DOWN)  SOLO <-> PARTNER,   Y (UP) leave GARDEN for partner / (DOWN partner) skip GARDEN
 */
public abstract class NoFlowerAutoBase extends LinearOpMode {

    protected enum Side { UP, DOWN }
    protected abstract boolean isRed();
    protected abstract Side side();

    //region tunables
    public static double AUTO_SECONDS = 30;
    public static double PARK_DEADLINE = 25.0;         // force the park from here (park is <= 3.6 s)
    public static double PARTNER_TIP_SECONDS = 4.0;     // DOWN partner: don't fire before the partner's TIP 1
    public static double INTAKE_POWER = 1.0;
    public static double SETTLE_SPEED = 2.0;            // in/s: "stopped" before a shot
    public static double SETTLE_MAX_MS = 400;
    public static double SHOT_TIMEOUT_MS = 1500;
    public static double SECOND_SHOT_TIMEOUT_MS = 1800; // includes the arm coming back down + reload
    public static double GARDEN_DWELL_MS = 500;
    public static double SWEEP_BACK_IN = 5.0;           // back out this far from the wall
    // CHANGED Dec 6 (fix 9): was SWEEP_SLIDE_IN = 4.0, a slide 4 in AWAY from the corner. Now the sweep slides TOWARD
    // the corner, to robot-center x SWEEP_X. Why (from the CAD + manual): the GARDEN balls are "placed in a line
    // starting in the ALLIANCE AREA" (from the corner), and the intake throat at floor level is only ~13.4 in wide
    // (lower intake wheels at CAD y -2.16 / -15.10), centered, ~2.1 in in from each side of the frame. From x 14.5 the
    // throat covers x 7.8-21.2: 1-2 balls. From x 10.5 it covers x 3.8-17.2: balls 2-4. Ball 1 touches the side wall
    // and no robot position gets it fully into the throat (frame would have to be inside the wall).
    public static double SWEEP_X = 10.5;                // robot center x for the second push (frame ~1.5 in off the wall)
    public static double SWEEP_DWELL_MS = 400;
    public static double INTAKE_AFTER_MS = 300;         // keep pulling a moment after the sweep
    // ADDED Dec 6 (fix 6): time limit on every drive. Was: a drive only ended when Pedro said it arrived, so a robot
    // pinned against the GARDEN balls / wall waited forever (the "stalls after the strafe" bug). Now each drive also
    // ends after its limit and the auto moves on. Limits are ~2x the modeled time + 1 s, so they never cut a normal drive.
    public static double LEG_TIMEOUT_MS = 4000;          // short legs (sweep moves, the drive into the GARDEN)
    public static double LONG_LEG_TIMEOUT_MS = 7000;     // long legs (start -> S1 from DOWN, GARDEN -> S2, strafe chain)
    //endregion

    //region poses (RED coordinates). Starts, shooting spots, GARDEN and PARK are the Alliance Auto ones.
    private static Pose redPose(double x, double y, double deg) { return new Pose(x, y, Math.toRadians(deg)); }
    // CHANGED Dec 6 (fix 11): starts moved onto tile seams so the drive team can line up by eye (seams per manual
    // Figure 9-4: V = 24 in, W = 48 in from the red wall). Checked against G304 (manual p.102): own side, touching the
    // wall, not touching a FLOWER or its volume, not in the LOADING ZONE.
    // CLOSE (UP): was x 56 (side 47 in from our wall). Now x 57: side nearest our wall ON seam W. Robot x 48-66.
    // FAR (DOWN): was x 62.5 (0.5 in from the center line). Now x 33: side nearest our wall ON seam V. Robot x 24-42,
    //   ~3 in from the top FLOWER (which straddles seam W, manual Figure 9-2 / 9-12), beside the corner tile.
    static final Pose START_UP = redPose(57.0, 9.0623, 90);
    static final Pose START_DOWN = redPose(33.0, 135.0, 270);
    static final Pose START_DOWN_FACING_HIVE = redPose(62.5, 135, 90);          // same spot, facing 90 (solo)
    // CHANGED Dec 6 (fix 6): was S1 = AllianceAutoBase.SHOOT_BOTTOM (x 56.85, y 28.99) and S2 = SHOOT_TOP (x 57.26,
    // y 112.47). Now both are centered on the CELL (x CELL_CENTER_X) and SHOT_FORWARD_IN closer to the hive.
    // Why: on the field shot 1 landed LEFT of the cell and hit the rim. The red cells are centered at about x 58.5
    // (measured off the field drawing: cell outline x ~48.0 - 69.4), so S1 sat ~1.7 in to the robot's left of center.
    // Shot 2 uses the same rule (centered + forward), as asked. Only the NO FLOWER autos use these; the old Alliance
    // autos and Main TeleOp keep their spots. Adjust these two numbers on the field if needed.
    public static final double CELL_CENTER_X = 58.5;   // move up if shots still go left of center (red, shot 1)
    public static final double SHOT_FORWARD_IN = 1.0;  // toward the hive; up if shots still hit the near rim
    static final Pose S1 = redPose(CELL_CENTER_X, 28.9887 + SHOT_FORWARD_IN, 90);
    static final Pose S2 = redPose(CELL_CENTER_X, 112.4669 - SHOT_FORWARD_IN, 270);
    static final Pose GARDEN = AllianceAutoBase.GARDEN;
    static final Pose PARK = AllianceAutoBase.PARK;

    // Bezier control points from tools/auto/safepaths.py (safe_legs.json). Headings don't matter here.
    static final Pose[] UP_TO_S1 = {redPose(56.6, 15.7, 0), redPose(56.7, 22.3, 0)};
    // RE-FIT Dec 6 (fix 6): was {redPose(55.2, 98.26, 0), redPose(29.98, 155.7, 0), redPose(-2.14, 24.27, 0)}. S1/S2 moved to the cell center, which brought this curve under 3.5 in from the hive frame leg; re-fit with tools/auto/safepaths.py (>= 3.95 in now).
    // RE-FIT Dec 6 (fix 7): was {redPose(58.66, 105.88, 0), redPose(25.77, 148.34, 0), redPose(-2.22, 22.44, 0)}, which passed only 2.0 in from the LEFT FLOWER.
    // Why: Red Up showed odometry can be 2-3 in off near the left side, so 2.0 in could clip the flower. Re-fit with
    // tools/auto/safepaths.py asking for 5 in: best possible here is 3.4 in from the flower, 4.0 in from the hive leg.
    static final Pose[] DOWN_TO_S1 = {redPose(67.79, 109.03, 0), redPose(18.05, 147.85, 0), redPose(0.18, 21.34, 0)};
    // (fix 10 added the 4-piece turning chain for a 270 start; fix 11 re-fit it for the x 33 start, below)
    // RE-FIT Dec 6 (fix 11) for the new FAR start (x 33, facing 270). Same rules as before:
    //   1: start -> DOWN_TURN_A  straight down 11 in, heading 270 (square while next to the top wall)
    //   2: -> DOWN_TURN_B  270 -> 180   3: -> DOWN_TURN_C  180 -> 90 (clockwise, two 90s, done by y 90)
    //   4: DOWN_TURN_C -> S1  heading 90, down the gap between the left FLOWER and the hive, then right to S1.
    // Checked (18x18 footprint, manual flower size): hive >= 3.99 in, flowers >= 3.05 in, walls >= 4.5 in once
    // off the start wall, >= 11 in from any wall while turning.
    static final Pose DOWN_TURN_A = redPose(33.0, 124.0, 270);
    static final Pose DOWN_TURN_B = redPose(30.0, 108.0, 180);
    static final Pose DOWN_TURN_C = redPose(27.0, 90.0, 90);
    static final Pose[] DOWN_TO_S1_1 = {redPose(33.0, 131.333, 0), redPose(33.0, 127.667, 0)};
    static final Pose[] DOWN_TO_S1_2 = {redPose(32.0, 118.667, 0), redPose(31.0, 113.333, 0)};
    static final Pose[] DOWN_TO_S1_3 = {redPose(29.0, 102.0, 0), redPose(28.0, 96.0, 0)};
    static final Pose[] DOWN_TO_S1_4 = {redPose(26.12, 84.75, 0), redPose(30.77, 68.56, 0), redPose(13.59, 29.89, 0)};
    // RE-FIT Dec 6 (fix 11) for the new FAR start (x 33). Was {(60.25, 129.76), (62.97, 135.3)} from x 62.5.
    // Never closer to the top FLOWER than the start (3.05 in), 11 in from the hive. (safepaths.py, manual flower size)
    static final Pose[] DOWN_TO_S2 = {redPose(28.71, 124.6, 0), redPose(54.23, 114.05, 0)};
    // NOT USED since Dec 6 (kept for reference): the old S1 -> GARDEN curve. It turned 180 while curving down INTO
    // the GARDEN, so the robot could swing its corner into the balls before it was square to them.
    static final Pose[] S1_TO_GARDEN = {redPose(57.17, 29.05, 0), redPose(11.28, 17.01, 0)};
    // ADDED Dec 6: the spot straight above the GARDEN, on the S1 line (y 28.99), already facing the balls (270).
    // S1 -> here is a straight strafe left while turning 90 -> 270; here -> GARDEN is a straight 18 in drive forward.
    // 18x18 footprint checked over the whole turn: >= 2.3 in off the left wall, corners stay below y 42 (hive frame
    // starts at y 50), so either spin direction is safe.
    // CHANGED Dec 6 (fix 3): x was 11.2818 (straight above the GARDEN, 2.3 in from the left wall). Now 14.5.
    // Why: the robot rammed the left wall on the field. A square robot needs 9 in from its center to the wall, but
    // a robot still mid-turn sticks out up to 12.7 in (half the diagonal), and Pedro can miss by 1-2 in. At x 14.5
    // even a 45 deg robot clears the wall by 1.8 in. The drive into the GARDEN then slides 3.2 in left over 18 in,
    // already square (the align hold happens first), which is the same 2.3 in wall gap the GARDEN always had.
    // CHANGED Dec 6 (fix 5): x 14.5 -> 22. ABOVE_GARDEN is where the robot holds to finish turning (the align hold).
    // Why: a robot that is still mid-turn sticks out further (up to 12.7 in from its center). Testing every turn lag
    // showed that with the hold at 14.5, a turn 45 deg late only tolerates 1.8 in of odometry drift before touching the
    // wall. Holding at x 22, a half-turned robot is still 9.3 in from the wall, and it only moves closer once it is
    // square, so the tolerance is 5.5 in of drift for ANY turn lag.
    static final Pose ABOVE_GARDEN = redPose(22.0, 28.9887, 270);
    // ADDED Dec 6 (fix 4): where the strafe + turn route enters the GARDEN: straight below ABOVE_GARDEN (x 14.5), not
    // the old GARDEN x 11.28. Why: on the field the robot ended pressed into the left wall with the balls beside it,
    // so its real x was 2-3+ in closer to that wall than odometry said. Driving straight down at x 14.5 keeps the
    // robot's side 5.5 in off the wall: it can only touch if odometry is off by more than 5.5 in. The 18 in wide
    // intake (x 5.5 - 23.5) still covers the 23 in GARDEN strip, and the sweep slides AWAY from the wall.
    static final Pose GARDEN_IN = redPose(14.5, 11.0146, 270);
    // ADDED Dec 6 (fix 2): the strafe is split into 3 straight pieces on the same line so the turn is done EARLY:
    //   S1 -> TURN_MID: 90 -> 180 (first 35%),  TURN_MID -> TURN_DONE: 180 -> 270 (next 35%),  TURN_DONE -> ABOVE_GARDEN: 270.
    // Why: one 90 -> 270 piece ran out of path before the robot finished turning (strafing at full speed leaves the
    // wheels little power to turn), and a single 180 deg target is ambiguous (left or right is the same distance), which
    // made the heading controller jitter. Two 90 deg pieces have no ambiguity, and the last 30% gives the turn time to
    // catch up. Footprint checked: >= 2.3 in off the left wall, corners below y 41.8 (hive frame starts at y 50).
    static final Pose TURN_MID = redPose(40.90, 28.9887, 180);
    static final Pose TURN_DONE = redPose(24.95, 28.9887, 270);
    public static double ALIGN_TOL_DEG = 3.0;       // heading must be this close to 270 before driving into the balls
    public static double ALIGN_TIMEOUT_MS = 1200;   // ...or give up waiting after this long (CHANGED Dec 6: was 800; time is spare)

    // ADDED Dec 6: LEFT WALL detection during "strafe + turn" and "align" (red: x = 0 wall; blue: x = 144, mirrored).
    // The strafe ends ~2.3 in from that wall and Pedro can miss its target by 1-2 in, so the robot can touch it.
    // HIT = odometry says we still need to go further toward the wall (more than WALL_PUSH_IN), but the robot has
    // stopped moving toward it (under WALL_STALL_SPEED in/s), and it's near the wall per odometry (within WALL_NEAR_IN),
    // for WALL_STALL_S in a row. Then: reset x to where the robot's center must be when touching the wall
    // (half its width along x at the current heading: 9 in when square), so odometry drift is corrected, and Pedro
    // pulls it back out to the planned spot. Only once per run.
    public static double WALL_NEAR_IN = 18;          // red x below this (center) counts as "near the left wall"
    public static double WALL_PUSH_IN = 1.0;         // still this far short of the target x = Pedro is pushing toward it
    public static double WALL_CURRENT_A = 6.0;       // total of the 4 drive motors; creeping onto the target draws far less.
                                                     // Watch "Left wall" telemetry on a real bump and adjust if needed.
    public static double WALL_STALL_SPEED = 1.5;     // in/s toward the wall
    public static double WALL_STALL_S = 0.25;
    public static boolean WALL_DETECT_ON = true;
    // RE-FIT Dec 6 (fix 6): was {redPose(13.08, 30.48, 0), redPose(15.71, 100.17, 0), redPose(36.42, 110.77, 0)}. S1/S2 moved to the cell center, which brought this curve under 3.5 in from the hive frame leg; re-fit with tools/auto/safepaths.py (>= 3.95 in now).
    static final Pose[] S1_TO_S2 = {redPose(12.72, 26.53, 0), redPose(14.95, 103.46, 0), redPose(37.83, 111.92, 0)};   // re-fit for BOTH spin directions of the 180 turn (>= 3.96 in)
    // RE-FIT Dec 6 (fix 6): was {redPose(-9.45, 105.2, 0), redPose(48.5, 23.46, 0), redPose(11.28, 17.02, 0)}. S1/S2 moved to the cell center, which brought this curve under 3.5 in from the hive frame leg; re-fit with tools/auto/safepaths.py (>= 3.95 in now). Last point kept straight above the GARDEN (intake-first approach).
    static final Pose[] S2_TO_GARDEN = {redPose(-9.37, 110.0, 0), redPose(50.8, 21.15, 0), redPose(11.28, 17.02, 0)};
    // RE-FIT Dec 6 (fix 6): was {redPose(45.55, 43.62, 0), redPose(1.64, 108.37, 0)}. S1/S2 moved to the cell center, which brought this curve under 3.5 in from the hive frame leg; re-fit with tools/auto/safepaths.py (>= 3.95 in now).
    static final Pose[] GARDEN_TO_S2 = {redPose(44.12, 43.48, 0), redPose(-0.05, 109.32, 0)};
    // ADDED Dec 6 (fix 6): GARDEN_IN -> S2, used after the strafe + turn pickup (starts at x 14.5, not the GARDEN's 11.28).
    // Fit with tools/auto/safepaths.py: >= 4.0 in from the hive frame leg, 3.4 s.
    static final Pose[] GARDEN_IN_TO_S2 = {redPose(41.83, 43.5, 0), redPose(1.97, 110.83, 0)};
    // ADDED Dec 6 (fix 7): S2 -> GARDEN_IN for DOWN partner mode. Same lesson as the strafe + turn route: enter the GARDEN
    // at x 14.5 (5.5 in off the left wall), straight down, intake first (last point straight above GARDEN_IN).
    // Fit with safepaths.py: >= 4.0 in from the hive leg, 3.4 s. Was: S2_TO_GARDEN into the old GARDEN x 11.28 (2.3 in).
    static final Pose[] S2_TO_GARDEN_IN = {redPose(-5.69, 112.31, 0), redPose(49.48, 27.06, 0), redPose(14.5, 17.02, 0)};
    static final Pose[] S2_TO_PARK = {redPose(34.01, 112.61, 0), redPose(48.82, 123.18, 0)};
    static final Pose[] S1_TO_PARK = {redPose(21.62, 21.48, 0), redPose(12.79, 100.52, 0)};
    //endregion

    // Routine picker removed. Was: dpad up/down switched routines in init. Now: always the full route.
    // Why: the drive team should only have to place the robot and press play; a bumped dpad could
    // silently drop the auto to preload + park.

    private Follower follower;
    private CheckmateBot robot;
    private Catapult catapult;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private double startDelay = 0;
    private boolean partnerMode = false;   // DOWN only
    private boolean toggleY = false;       // UP: leave GARDEN; DOWN partner: skip GARDEN
    private boolean parking = false;
    private String step = "init";
    // left wall detection state (ADDED Dec 6)
    private boolean wallCorrected = false;
    private double wallLastX = Double.NaN, wallLastY = 0, wallLastT = 0, wallStallStart = -1;
    private String wallMsg = "not hit";
    private String lastTimeout = "none";   // ADDED Dec 6 (fix 6): which drive hit its time limit, if any
    private double wallTargetX = 14.5;   // red x the current garden approach is aiming for (ADDED Dec 6, fix 4)

    //region mirroring
    protected Pose forAlliance(Pose red) {
        if (isRed()) return red;
        return new Pose(144 - red.x(), 144 - red.y(), red.heading() + Math.PI);
    }
    private Pose toRed(Pose field) { return forAlliance(field); }   // the rotation undoes itself
    //endregion

    private Pose startPose() {
        if (side() == Side.UP) return START_UP;
        // CHANGED Dec 6 (fix 10): was "partnerMode ? START_DOWN : START_DOWN_FACING_HIVE" (solo started facing 90).
        // Now DOWN always starts facing 270 (START_DOWN), as the team places the robot. Solo turns to 90 on the way
        // to S1 (see DOWN_TO_S1_1..4).
        return START_DOWN;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Constants.savedPoseFromAuto = false;
        follower = Constants.create(hardwareMap);
        robot = new CheckmateBot(this);
        robot.showTelemetry = false;
        catapult = robot.catapult;

        // ---------- INIT menu ----------
        boolean pLeft = false, pRight = false, pX = false, pY = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_right && !pRight) startDelay = Math.min(10, startDelay + 1);
            if (gamepad1.dpad_left && !pLeft) startDelay = Math.max(0, startDelay - 1);
            if (gamepad1.x && !pX && side() == Side.DOWN) partnerMode = !partnerMode;
            if (gamepad1.y && !pY) toggleY = !toggleY;
            pLeft = gamepad1.dpad_left;
            pRight = gamepad1.dpad_right; pX = gamepad1.x; pY = gamepad1.y;

            Pose start = forAlliance(startPose());
            follower.setPose(start);   // the start pose depends on the mode, so set it every init loop
            follower.update();

            telemetry.addData("NO-FLOWER auto", "%s %s", isRed() ? "RED" : "BLUE", side());
            telemetry.addData("Start delay (dpad L/R)", "%.0f s", startDelay);
            if (side() == Side.DOWN) {
                telemetry.addData("X: mode", partnerMode
                        ? "PARTNER (partner tips first, I shoot the TOP cell at " + PARTNER_TIP_SECONDS + " s)" : "SOLO");
                if (partnerMode) telemetry.addData("Y: skip GARDEN (partner takes it)", toggleY);
            } else {
                telemetry.addData("Y: leave GARDEN for partner", toggleY);
            }
            telemetry.addData("Catapult", "%s, %d balls per shot%s", Catapult.modeName(), Catapult.BALLS_PER_SHOT,
                    Catapult.BALLS_PER_SHOT < 4 ? " (leftover preload goes in at S2 first)" : "");
            telemetry.addData("Place robot at", "x %.1f  y %.1f  FACING %.0f deg  (4 POLLEN loaded)",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            // ADDED Dec 6: what the Pinpoint reads right now. It should match "Place robot at". If the heading here
            // isn't the start heading, the auto will turn and drive the wrong way.
            telemetry.addData("Pinpoint reads", "x %.1f  y %.1f  heading %.0f deg",
                    follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        if (isStopRequested()) return;

        // FIXED Dec 6: set the start pose again right after START, then read it back.
        // Was: the start pose was only set during INIT. On the field the robot turned 90 deg LEFT and strafed
        // into the hive: the INIT pose didn't stick, so Pedro thought the heading was 0 instead of 90 and
        // "corrected" by turning. Its whole map of the field was rotated 90 deg, so "drive up to S1" became a sideways
        // drive into the hive. bachqn hit the same bug in Pedro Path Check (commit fdc6a79); Pedro's own Tests
        // also do this. Why: setting it after START is the only point where nothing can overwrite it.
        follower.setPose(forAlliance(startPose()));
        follower.update();

        Constants.savedIsRed = isRed();
        autoTimer.reset();
        schedule(routine());

        // ---------- run ----------
        while (opModeIsActive()) {
            robot.updateVoltage();
            follower.update();
            if (!parking && autoTimer.seconds() >= PARK_DEADLINE) {   // whatever happens, park on time
                Scheduler.reset();
                robot.setIntakePower(0);
                schedule(park());
            }
            Scheduler.execute();
            checkLeftWall();   // ADDED Dec 6: notices the robot pushing into the left wall after the strafe + turn
            catapult.update();
            robot.updateIntake();   // the intake pauses itself while the catapult fires/returns

            Constants.savedPose = follower.pose();
            Constants.savedPoseFromAuto = true;

            telemetry.addData("NO-FLOWER", "%s %s  step: %s", isRed() ? "RED" : "BLUE", side(), step);
            telemetry.addData("Time", "%.1f s%s", autoTimer.seconds(), parking ? "  (parking)" : "");
            telemetry.addData("Left wall", wallMsg);
            telemetry.addData("Timed out", lastTimeout);   // ADDED Dec 6 (fix 6): "none" on a clean run
            telemetry.addData("Catapult", "%s  shots released: %d", catapult.status(), catapult.getReleaseCount());
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        robot.stopMechanisms();
    }

    // ---------- the routine ----------
    private Command routine() {
        List<Command> s = new ArrayList<>();
        s.add(waitMs(startDelay * 1000));
        boolean leftover = Catapult.BALLS_PER_SHOT < 4;   // a preload ball stays in the robot after shot 1

        if (side() == Side.DOWN && partnerMode) {
            // TOP cell only goes up after the partner's TIP 1
            s.add(mark("to S2"));
            s.add(parallel(go(follow(follower, curve(START_DOWN, DOWN_TO_S2, S2, false)), LONG_LEG_TIMEOUT_MS), catapult.homeCommand()));
            s.add(waitUntil(() -> autoTimer.seconds() >= PARTNER_TIP_SECONDS));
            s.add(shootHere(leftover));                       // preload into the TOP cell (twice if it doesn't fit)
            if (!toggleY) {
                // CHANGED Dec 6 (fix 7): was gardenFrom(S2, S2_TO_GARDEN, true) into the old GARDEN (x 11.28) and back
                // with GARDEN_TO_S2. Now into GARDEN_IN (x 14.5) and back with GARDEN_IN_TO_S2, same as the solo routes.
                s.add(gardenFromIn(S2, S2_TO_GARDEN_IN));
                s.add(mark("garden -> S2"));
                s.add(go(follow(follower, curve(GARDEN_IN, GARDEN_IN_TO_S2, S2, false)), LONG_LEG_TIMEOUT_MS));
                s.add(shootHere(leftover));
            }
        } else {
            Pose start = startPose();
            s.add(mark("to S1"));
            // CHANGED Dec 6 (fix 10): DOWN uses the 4-piece turning chain (starts facing 270); UP is unchanged.
            Command firstDrive = side() == Side.UP
                    ? follow(follower, curve(start, UP_TO_S1, S1, true))
                    : follow(follower, Paths.path(
                        curve(START_DOWN, DOWN_TO_S1_1, DOWN_TURN_A, false),
                        curve(DOWN_TURN_A, DOWN_TO_S1_2, DOWN_TURN_B, true),
                        curve(DOWN_TURN_B, DOWN_TO_S1_3, DOWN_TURN_C, true),
                        curve(DOWN_TURN_C, DOWN_TO_S1_4, S1, false)));
            s.add(parallel(go(firstDrive, LONG_LEG_TIMEOUT_MS), catapult.homeCommand()));
            s.add(shoot());                                   // TIP 1
            boolean doGarden = !(side() == Side.UP && toggleY);
            Pose gardenBase = GARDEN;   // ADDED Dec 6 (fix 4): where the pickup ends; the leg to S2 starts here
            if (doGarden) {
                if (leftover) {
                    // the leftover preload ball goes into the TOP cell first (G407: never hold 5)
                    s.add(mark("S1 -> S2 (leftover)"));
                    s.add(intakeOn());                        // feeds the leftover once the arm is down
                    s.add(go(follow(follower, curve(S1, S1_TO_S2, S2, true)), LONG_LEG_TIMEOUT_MS));
                    s.add(intakeOff());
                    s.add(shoot());
                    s.add(gardenFrom(S2, S2_TO_GARDEN, true));
                } else {
                    // CHANGED Dec 6: was gardenFrom(S1, S1_TO_GARDEN, true), one curve that turned 180 while driving
                    // into the balls. Now: strafe left + turn, then drive straight forward into the GARDEN.
                    // Why: the robot is square to the balls before the intake reaches them, so it can't clip them.
                    s.add(gardenStrafeTurnFromS1());
                    gardenBase = GARDEN_IN;
                }
                s.add(mark("garden -> S2"));
                // CHANGED Dec 6 (fix 4): starts from where the pickup actually ends (GARDEN_IN after the strafe + turn route).
                s.add(go(follow(follower, curve(gardenBase, gardenBase == GARDEN_IN ? GARDEN_IN_TO_S2 : GARDEN_TO_S2, S2, false)), LONG_LEG_TIMEOUT_MS));
                s.add(shootHere(leftover));
            }
        }
        s.add(park());
        return sequential(s.toArray(new Command[0]));
    }

    /**
     * ADDED Dec 6: S1 -> GARDEN in two straight moves: (1) strafe left along y 29 while turning 180, ending right
     * above the GARDEN facing the balls; (2) intake on, drive straight forward 18 in into the GARDEN; then the same
     * sweep as gardenFrom(). Visualizer file: tools/auto/NoFlower_UP_solo.pp (13.8 s total).
     */
    private Command gardenStrafeTurnFromS1() {
        return sequential(
                mark("strafe + turn"),
                // CHANGED Dec 6 (fix 2): was follow(line(S1, ABOVE_GARDEN)), one 90 -> 270 piece. Now 3 pieces in one
                // chain (no stop between them): turn 90 -> 180, turn 180 -> 270, then straight with the turn finished.
                go(follow(follower, Paths.path(line(S1, TURN_MID), line(TURN_MID, TURN_DONE), line(TURN_DONE, ABOVE_GARDEN))), LONG_LEG_TIMEOUT_MS),
                // ADDED Dec 6 (fix 2): hold ABOVE_GARDEN until the heading is within ALIGN_TOL_DEG of 270 (max
                // ALIGN_TIMEOUT_MS). Why: Pedro ends a path when the POSITION is reached, not the heading, so a late turn
                // used to carry into the drive forward and fight it (the jitter).
                mark("align"),
                // CHANGED Dec 6 (fix 6): removed instant(() -> follower.hold(ABOVE_GARDEN)). Pedro already holds the end of
                // the strafe on its own (same as after every other path in this auto); the extra hold was the only Pedro
                // call here that no other working drive uses, so it was a suspect for the stall. Now we only WAIT for the
                // heading (or ALIGN_TIMEOUT_MS), then the next drive starts the normal way.
                race(waitUntil(() -> headingErrDeg(forAlliance(ABOVE_GARDEN)) < ALIGN_TOL_DEG), waitMs(ALIGN_TIMEOUT_MS)),
                mark("to garden"),
                intakeOn(),
                // CHANGED Dec 6 (fix 4): was line(ABOVE_GARDEN, GARDEN), which slid 3.2 in toward the wall on the way in.
                // Now straight down at x 14.5 (see GARDEN_IN).
                instant(() -> wallTargetX = GARDEN_IN.x()),
                goNear(follow(follower, line(ABOVE_GARDEN, GARDEN_IN)), GARDEN_IN, LEG_TIMEOUT_MS),   // CHANGED Dec 6 (fix 8): goNear    // both 270: square the whole way, slides 7.5 in left while going down
                gardenSweep(GARDEN_IN));
    }

    /**
     * ADDED Dec 6: LEFT WALL detection (see WALL_* constants). Runs every loop, only acts during the strafe + turn and
     * the align hold. Uses the robot's own x change per loop for speed, so it doesn't depend on Pedro's velocity frame.
     */
    private void checkLeftWall() {
        double now = autoTimer.seconds();
        Pose red = toRed(follower.pose());
        double dt = Math.max(1e-3, now - wallLastT);
        double vTowardWall = Double.isNaN(wallLastX) ? 0 : -(red.x() - wallLastX) / dt;
        // ADDED Dec 6 (fix 6): total speed too, so a robot just speeding up near the wall can't count as "stuck"
        double vTotal = Double.isNaN(wallLastX) ? 0 : Math.hypot(red.x() - wallLastX, red.y() - wallLastY) / dt;
        wallLastX = red.x(); wallLastY = red.y(); wallLastT = now;

        boolean intoGarden = step.equals("to garden") || step.equals("garden sweep");   // CHANGED Dec 6 (fix 9): + sweep
        boolean active = WALL_DETECT_ON && !wallCorrected
                && (step.equals("strafe + turn") || step.equals("align") || intoGarden);   // CHANGED Dec 6: + "to garden"
        double targetX = intoGarden ? wallTargetX : ABOVE_GARDEN.x();
        boolean pushing = red.x() - targetX > WALL_PUSH_IN;   // target is still further toward the wall
        boolean stalled = vTowardWall < WALL_STALL_SPEED && vTotal < WALL_STALL_SPEED;   // CHANGED Dec 6 (fix 6): + total
        boolean near = red.x() < WALL_NEAR_IN;
        if (!(active && pushing && stalled && near)) { wallStallStart = -1; return; }
        // drive current is only read here (each read is a slow hub call), when everything else already says "stuck"
        double amps = 0;
        for (com.qualcomm.robotcore.hardware.DcMotorEx m : robot.drivetrain)
            amps += m.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
        wallMsg = String.format(java.util.Locale.US, "stalled near wall, drive %.1f A (need %.1f)", amps, WALL_CURRENT_A);
        if (amps < WALL_CURRENT_A) { wallStallStart = -1; return; }   // slow creep onto the target, not a wall
        if (wallStallStart < 0) { wallStallStart = now; return; }
        if (now - wallStallStart < WALL_STALL_S) return;

        // touching the wall: center x = half the robot's width along x at this heading
        double h = red.heading();
        double contactX = 9.0 * (Math.abs(Math.cos(h)) + Math.abs(Math.sin(h)));
        follower.setPose(forAlliance(new Pose(contactX, red.y(), h)));
        wallCorrected = true;
        wallMsg = String.format(java.util.Locale.US, "HIT at %.1f s (%.1f A): odometry x %.1f -> %.1f (corrected)", now, amps, red.x(), contactX);
    }

    /** ADDED Dec 6 (fix 6): run a follow(...) command, but give up after ms (see LEG_TIMEOUT_MS) and record which
     *  drive timed out, so it shows on the Driver Station ("Timed out"). */
    private Command go(Command followCmd, double ms) {
        return race(followCmd,
                sequential(waitMs(ms), instant(() -> lastTimeout = step + " @ " + String.format(java.util.Locale.US, "%.1f s", autoTimer.seconds()))));
    }

    /**
     * ADDED Dec 6 (fix 8): like go(), but ALSO ends as soon as the robot is within NEAR_END_IN of the red target and
     * almost stopped. Why (from Pedro's docs, Follow States): follow() only finishes when the follower is "not busy",
     * which means STOPPED AT the target. A pickup that gets blocked by the balls an inch short never gets there, so
     * it used to wait forever (the stall). Pedro's docs suggest a looser end check for exactly this case; this one uses
     * only the pose and speed, which our Pedro version definitely has.
     */
    public static double NEAR_END_IN = 3.0;
    private Command goNear(Command followCmd, Pose redTarget, double ms) {
        return race(go(followCmd, ms),
                waitUntil(() -> {
                    Pose r = toRed(follower.pose());
                    return Math.hypot(r.x() - redTarget.x(), r.y() - redTarget.y()) < NEAR_END_IN && speed() < SETTLE_SPEED;
                }));
    }

    /** Degrees between the robot's heading and the target pose's heading (0-180). */
    private double headingErrDeg(Pose target) {
        double d = target.heading() - follower.pose().heading();
        return Math.abs(Math.toDegrees(Math.atan2(Math.sin(d), Math.cos(d))));
    }

    /** ADDED Dec 6 (fix 7): drive to GARDEN_IN (x 14.5) with the intake on, then sweep. Used by DOWN partner. */
    private Command gardenFromIn(Pose from, Pose[] ctrl) {
        return sequential(
                mark("to garden"),
                intakeOn(),
                instant(() -> wallTargetX = GARDEN_IN.x()),
                goNear(follow(follower, curve(from, ctrl, GARDEN_IN, false)), GARDEN_IN, LONG_LEG_TIMEOUT_MS),   // heading stays 270
                gardenSweep(GARDEN_IN));
    }

    /** Drive to the GARDEN with the intake on, then sweep it so all 4 come in. */
    private Command gardenFrom(Pose from, Pose[] ctrl, boolean turn) {
        return sequential(
                mark("to garden"),
                intakeOn(),
                instant(() -> wallTargetX = GARDEN.x()),
                goNear(follow(follower, curve(from, ctrl, GARDEN, turn)), GARDEN, LONG_LEG_TIMEOUT_MS),   // CHANGED Dec 6 (fix 8)
                gardenSweep(GARDEN));
    }

    /** At the GARDEN: dwell, back out, slide sideways (away from the wall), push in again, dwell, return to base.
     *  CHANGED Dec 6 (fix 4): takes the base pose (GARDEN or GARDEN_IN) instead of always GARDEN. */
    private Command gardenSweep(Pose base) {
        Pose back = new Pose(base.x(), base.y() + SWEEP_BACK_IN, base.heading());
        Pose slideOut = new Pose(SWEEP_X, back.y(), base.heading());   // CHANGED Dec 6 (fix 9): toward the corner
        Pose slideIn = new Pose(SWEEP_X, base.y(), base.heading());
        return sequential(
                waitMs(GARDEN_DWELL_MS),
                mark("garden sweep"),
                goNear(follow(follower, line(base, back)), back, LEG_TIMEOUT_MS),
                instant(() -> wallTargetX = SWEEP_X),   // wall check watches this slide (ADDED Dec 6, fix 9)
                goNear(follow(follower, line(back, slideOut)), slideOut, LEG_TIMEOUT_MS),
                goNear(follow(follower, line(slideOut, slideIn)), slideIn, LEG_TIMEOUT_MS),   // pushes into the balls again
                waitMs(SWEEP_DWELL_MS),
                waitMs(INTAKE_AFTER_MS),
                intakeOff(),
                // back to the base pose so the next path starts where it was planned from
                instant(() -> wallTargetX = base.x()),
                goNear(follow(follower, line(slideIn, base)), base, LEG_TIMEOUT_MS));
    }

    /** One shot after the robot has stopped. Ends when the ball is released (or times out). */
    private Command shoot() {
        return sequential(
                mark("shoot"),
                race(waitUntil(() -> !follower.isBusy() && speed() < SETTLE_SPEED), waitMs(SETTLE_MAX_MS)),
                race(catapult.fireCommand(), waitMs(SHOT_TIMEOUT_MS)));
    }

    /** At S2: shoot, and if the cup holds fewer than 4, reload with the intake and shoot again. */
    private Command shootHere(boolean twice) {
        if (!twice) return shoot();
        return sequential(shoot(),
                intakeOn(),   // paused automatically until the arm is back down, then feeds the rest
                race(catapult.fireCommand(), waitMs(SECOND_SHOT_TIMEOUT_MS)),
                intakeOff());
    }

    private double speed() { return Math.hypot(follower.velocity().vx, follower.velocity().vy); }
    private Command intakeOn() { return instant(() -> robot.setIntakePower(INTAKE_POWER)); }
    private Command intakeOff() { return instant(() -> robot.setIntakePower(0)); }
    private Command mark(String name) { return instant(() -> step = name); }

    /** Park in our LOADING ZONE from wherever the robot is (math in RED coordinates). */
    /**
     * FIXED Dec 6: park, then STOP the drive. Was: Pedro kept holding the PARK pose for the rest of AUTO. PARK is
     * only ~1.6 in from the left wall (18 in robot, center x 10.57), so with an inch or two of odometry drift the
     * "target" was inside the wall and the robot kept driving into it until the buzzer (Red Up SAFE: ~25 s).
     */
    private Command park() {
        // CHANGED Dec 6 (fix 6): parkPath() wrapped in go(..., LONG_LEG_TIMEOUT_MS) so a blocked park can't hang either
        return sequential(go(parkPath(), LONG_LEG_TIMEOUT_MS), waitMs(PARK_SETTLE_MS), instant(() -> follower.stop()));
    }
    public static double PARK_SETTLE_MS = 300;   // let it settle on the spot before the motors go off

    private Command parkPath() {
        return lazy(() -> {
            parking = true;
            step = "park";
            robot.setIntakePower(0);
            Pose here = toRed(follower.pose());
            if (Math.hypot(S2.x() - here.x(), S2.y() - here.y()) < 3)
                return follow(follower, curve(here, S2_TO_PARK, PARK, true));
            if (Math.hypot(S1.x() - here.x(), S1.y() - here.y()) < 3)
                return follow(follower, curve(here, S1_TO_PARK, PARK, true));
            if (Math.hypot(PARK.x() - here.x(), PARK.y() - here.y()) < 0.5)
                return instant(() -> follower.hold(forAlliance(PARK)));
            // somewhere else (a path was cut off by the deadline): go along the left side, clear of the hive
            double laneX = AllianceAutoBase.PARK_LANE_X;
            if (here.x() > laneX + 6) {
                Pose lane = new Pose(laneX, here.y(), PARK.heading());
                return follow(follower, Paths.path(line(here, lane), line(lane, PARK)));
            }
            return follow(follower, line(here, PARK));
        });
    }

    /** Straight line between two RED poses, for this alliance. */
    private Path line(Pose redFrom, Pose redTo) {
        Pose a = forAlliance(redFrom), b = forAlliance(redTo);
        return Paths.line(a, b).linear(a, b);
    }

    /** Bezier through any number of RED control points, for this alliance. */
    private Path curve(Pose redFrom, Pose[] ctrl, Pose redTo, boolean turnAlongTheWay) {
        Pose a = forAlliance(redFrom), b = forAlliance(redTo);
        Pose[] all = new Pose[ctrl.length + 2];
        all[0] = a;
        for (int i = 0; i < ctrl.length; i++) all[i + 1] = forAlliance(ctrl[i]);
        all[all.length - 1] = b;
        Path p = Paths.curve(all);
        return turnAlongTheWay ? p.linear(a, b) : p.constant(a);
    }
}
