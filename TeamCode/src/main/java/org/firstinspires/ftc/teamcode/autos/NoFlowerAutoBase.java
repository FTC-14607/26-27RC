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
 *   UP solo:          start -> S1 shoot (TIP 1) -> GARDEN -> S2 shoot -> PARK              (~12 s)
 *   UP leave garden:  start -> S1 shoot (TIP 1) -> PARK  (partner takes the GARDEN)         (~5.5 s)
 *   DOWN solo:        start FACING THE HIVE -> S1 shoot (TIP 1) -> GARDEN -> S2 shoot -> PARK (~15 s)
 *   DOWN partner:     start -> S2, wait for the partner's TIP 1, shoot preload -> GARDEN -> S2 shoot -> PARK
 *                     (our 4 + 4 = 8 = TIP 2 if every ball goes in)                        (~17.5 s)
 *   SAFE (any start): preload shot + PARK only.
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
 * INIT (gamepad 1): dpad up/down  FULL / SAFE,  dpad left/right  start delay,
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
    public static double SWEEP_SLIDE_IN = 4.0;          // then slide along the GARDEN this far
    public static double SWEEP_DWELL_MS = 400;
    public static double INTAKE_AFTER_MS = 300;         // keep pulling a moment after the sweep
    //endregion

    //region poses (RED coordinates). Starts, shooting spots, GARDEN and PARK are the Alliance Auto ones.
    private static Pose redPose(double x, double y, double deg) { return new Pose(x, y, Math.toRadians(deg)); }
    static final Pose START_UP = AllianceAutoBase.START_UP;
    static final Pose START_DOWN = AllianceAutoBase.START_DOWN;                 // facing 270 (partner mode)
    static final Pose START_DOWN_FACING_HIVE = redPose(62.5, 135, 90);          // same spot, facing 90 (solo)
    static final Pose S1 = AllianceAutoBase.SHOOT_BOTTOM;
    static final Pose S2 = AllianceAutoBase.SHOOT_TOP;
    static final Pose GARDEN = AllianceAutoBase.GARDEN;
    static final Pose PARK = AllianceAutoBase.PARK;

    // Bezier control points from tools/auto/safepaths.py (safe_legs.json). Headings don't matter here.
    static final Pose[] UP_TO_S1 = {redPose(56.6, 15.7, 0), redPose(56.7, 22.3, 0)};
    static final Pose[] DOWN_TO_S1 = {redPose(55.2, 98.26, 0), redPose(29.98, 155.7, 0), redPose(-2.14, 24.27, 0)};
    static final Pose[] DOWN_TO_S2 = {redPose(60.25, 129.76, 0), redPose(62.97, 135.3, 0)};
    static final Pose[] S1_TO_GARDEN = {redPose(57.17, 29.05, 0), redPose(11.28, 17.01, 0)};
    static final Pose[] S1_TO_S2 = {redPose(13.08, 30.48, 0), redPose(15.71, 100.17, 0), redPose(36.42, 110.77, 0)};
    static final Pose[] S2_TO_GARDEN = {redPose(-9.45, 105.2, 0), redPose(48.5, 23.46, 0), redPose(11.28, 17.02, 0)};
    static final Pose[] GARDEN_TO_S2 = {redPose(45.55, 43.62, 0), redPose(1.64, 108.37, 0)};
    static final Pose[] S2_TO_PARK = {redPose(34.01, 112.61, 0), redPose(48.82, 123.18, 0)};
    static final Pose[] S1_TO_PARK = {redPose(21.62, 21.48, 0), redPose(12.79, 100.52, 0)};
    //endregion

    private enum Routine { FULL, SAFE }

    private Follower follower;
    private CheckmateBot robot;
    private Catapult catapult;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private Routine routine = Routine.FULL;
    private double startDelay = 0;
    private boolean partnerMode = false;   // DOWN only
    private boolean toggleY = false;       // UP: leave GARDEN; DOWN partner: skip GARDEN
    private boolean parking = false;
    private String step = "init";

    //region mirroring
    protected Pose forAlliance(Pose red) {
        if (isRed()) return red;
        return new Pose(144 - red.x(), 144 - red.y(), red.heading() + Math.PI);
    }
    private Pose toRed(Pose field) { return forAlliance(field); }   // the rotation undoes itself
    //endregion

    private Pose startPose() {
        if (side() == Side.UP) return START_UP;
        return partnerMode ? START_DOWN : START_DOWN_FACING_HIVE;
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
        boolean pUp = false, pDown = false, pLeft = false, pRight = false, pX = false, pY = false;
        while (opModeInInit()) {
            if ((gamepad1.dpad_up && !pUp) || (gamepad1.dpad_down && !pDown))
                routine = routine == Routine.FULL ? Routine.SAFE : Routine.FULL;
            if (gamepad1.dpad_right && !pRight) startDelay = Math.min(10, startDelay + 1);
            if (gamepad1.dpad_left && !pLeft) startDelay = Math.max(0, startDelay - 1);
            if (gamepad1.x && !pX && side() == Side.DOWN) partnerMode = !partnerMode;
            if (gamepad1.y && !pY) toggleY = !toggleY;
            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down; pLeft = gamepad1.dpad_left;
            pRight = gamepad1.dpad_right; pX = gamepad1.x; pY = gamepad1.y;

            Pose start = forAlliance(startPose());
            follower.setPose(start);   // the start pose depends on the mode, so set it every init loop
            follower.update();

            telemetry.addData("NO-FLOWER auto", "%s %s", isRed() ? "RED" : "BLUE", side());
            telemetry.addData("Routine (dpad up/down)", routine == Routine.FULL ? "FULL" : "SAFE (preload + park)");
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
            telemetry.update();
        }
        if (isStopRequested()) return;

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
            catapult.update();
            robot.updateIntake();   // the intake pauses itself while the catapult fires/returns

            Constants.savedPose = follower.pose();
            Constants.savedPoseFromAuto = true;

            telemetry.addData("NO-FLOWER", "%s %s  %s  step: %s", isRed() ? "RED" : "BLUE", side(), routine, step);
            telemetry.addData("Time", "%.1f s%s", autoTimer.seconds(), parking ? "  (parking)" : "");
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
            s.add(parallel(follow(follower, curve(START_DOWN, DOWN_TO_S2, S2, false)), catapult.homeCommand()));
            s.add(waitUntil(() -> autoTimer.seconds() >= PARTNER_TIP_SECONDS));
            s.add(shootHere(leftover));                       // preload into the TOP cell (twice if it doesn't fit)
            if (routine == Routine.FULL && !toggleY) {
                s.add(gardenFrom(S2, S2_TO_GARDEN, true));
                s.add(mark("garden -> S2"));
                s.add(follow(follower, curve(GARDEN, GARDEN_TO_S2, S2, false)));
                s.add(shootHere(leftover));
            }
        } else {
            Pose start = startPose();
            Pose[] firstLeg = side() == Side.UP ? UP_TO_S1 : DOWN_TO_S1;
            s.add(mark("to S1"));
            s.add(parallel(follow(follower, curve(start, firstLeg, S1, side() == Side.UP)), catapult.homeCommand()));
            s.add(shoot());                                   // TIP 1
            boolean doGarden = routine == Routine.FULL && !(side() == Side.UP && toggleY);
            if (doGarden) {
                if (leftover) {
                    // the leftover preload ball goes into the TOP cell first (G407: never hold 5)
                    s.add(mark("S1 -> S2 (leftover)"));
                    s.add(intakeOn());                        // feeds the leftover once the arm is down
                    s.add(follow(follower, curve(S1, S1_TO_S2, S2, true)));
                    s.add(intakeOff());
                    s.add(shoot());
                    s.add(gardenFrom(S2, S2_TO_GARDEN, true));
                } else {
                    s.add(gardenFrom(S1, S1_TO_GARDEN, true));
                }
                s.add(mark("garden -> S2"));
                s.add(follow(follower, curve(GARDEN, GARDEN_TO_S2, S2, false)));
                s.add(shootHere(leftover));
            }
        }
        s.add(park());
        return sequential(s.toArray(new Command[0]));
    }

    /** Drive to the GARDEN with the intake on, then sweep it so all 4 come in. */
    private Command gardenFrom(Pose from, Pose[] ctrl, boolean turn) {
        Pose back = new Pose(GARDEN.x(), GARDEN.y() + SWEEP_BACK_IN, GARDEN.heading());
        Pose slideOut = new Pose(GARDEN.x() + SWEEP_SLIDE_IN, back.y(), GARDEN.heading());
        Pose slideIn = new Pose(GARDEN.x() + SWEEP_SLIDE_IN, GARDEN.y(), GARDEN.heading());
        return sequential(
                mark("to garden"),
                intakeOn(),
                follow(follower, curve(from, ctrl, GARDEN, turn)),
                waitMs(GARDEN_DWELL_MS),
                mark("garden sweep"),
                follow(follower, line(GARDEN, back)),
                follow(follower, line(back, slideOut)),
                follow(follower, line(slideOut, slideIn)),
                waitMs(SWEEP_DWELL_MS),
                waitMs(INTAKE_AFTER_MS),
                intakeOff(),
                // back to the GARDEN pose so the next path starts where it was planned from
                follow(follower, line(slideIn, GARDEN)));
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
        return sequential(parkPath(), waitMs(PARK_SETTLE_MS), instant(() -> follower.stop()));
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
