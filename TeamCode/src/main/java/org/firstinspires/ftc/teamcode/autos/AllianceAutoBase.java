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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;
import org.firstinspires.ftc.teamcode.mechanisms.Catapult;

import java.util.ArrayList;
import java.util.List;

/**
 * NEW FILE (Dec 5 2026). The ONE auto. Four thin OpModes pick the alliance and start side:
 *   Red/Blue Alliance Up/Down Auto (one small file each).
 * Was: one red-only auto. ("RedUpAuto" below = the team's old hand-made auto, removed Dec 5, in git history.) Every pose here is written for RED and turned into BLUE by
 * rotating 180 deg around the field center (the BIOBUZZ field is rotationally symmetric: hives, gardens,
 * loading zones and flowers all map onto each other that way).
 *
 * Rules this follows (Competition Manual TU12):
 *   G304 start: fully on our side (x <= 72 for red), touching the wall, not in the LOADING ZONE, not
 *        touching a FLOWER, exactly 4 POLLEN preloaded. Both start poses below meet all of that.
 *   G402 never crosses to the other alliance's side. G407 never more than 4 balls (pickups only happen
 *        after the catapult fired). G409/G417 paths never drive under the hive or touch the frame.
 *   G418 POLLEN only comes out of a FLOWER through its bottom opening (the intake is at floor level).
 *   The hive's starting tilt is FIXED (the cell pointing at a FLOWER is down), so for red the BOTTOM
 *   cell (y ~ 57) is always up at the start; for blue it's the TOP cell (y ~ 87).
 *
 * Start sides:
 *   UP   = next to our up cell (red: bottom wall at x 56). Tip 1 with the preload in ~2 s.
 *   DOWN = next to our down cell (red: top wall at x 62.5; x 56 would touch the top FLOWER = G304.D).
 *          BLUE DOWN is tight: the robot must be on blue's side (center x >= 81) and clear of the audience
 *          FLOWER (x >= 91.15 per the visualizer), so center x 81.5, with about 0.5 in to spare each way. CHECK ON
 *          THE REAL FIELD (tape tolerance is +-1 in); if it touches, slide it, the auto starts from its own pose.
 *          SOLO: drive around to the up cell and do everything UP does (~4.5 s later).
 *          PARTNER: shoot the preload into the top cell AFTER the partner's tip 1 flips the hive
 *          (waits until PARTNER_TIP_SECONDS), then take only the TOP FLOWER. Pair with a partner
 *          running UP with "leave TOP FLOWER" on.
 *
 * INIT controls (gamepad 1):  dpad left/right start delay  (no routine picker: always the full route),
 *   X  (DOWN only) SOLO <-> PARTNER,   Y  (UP: leave TOP FLOWER for partner) / (DOWN partner: also LEFT FLOWER)
 */
public abstract class AllianceAutoBase extends LinearOpMode {

    protected enum Side { UP, DOWN }

    /** Subclasses say which alliance and side this OpMode is. */
    protected abstract boolean isRed();
    protected abstract Side side();

    //region constants (all in RED field coordinates)
    public static double AUTO_SECONDS = 30;
    public static double PARK_DRIVE_SECONDS = 5.0;
    public static double CYCLE_SECONDS = 7.0;
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_DWELL_MS = 500;
    public static double SHOT_TIMEOUT_MS = 1500;
    public static double PARK_LANE_X = 26.7;
    public static double PARTNER_TIP_SECONDS = 4.0;   // DOWN+PARTNER: don't fire before this (partner's tip 1)

    protected static Pose redPose(double x, double y, double deg) { return new Pose(x, y, Math.toRadians(deg)); }

    // starts
    static final Pose START_UP = redPose(56, 9.0623, 90);              // RedUpAuto start
    static final Pose START_DOWN = redPose(62.5, 135, 270);            // touches the top wall; x 62.5 clears the top FLOWER (red) and the audience FLOWER (blue), see header
    // shooting spots (team-tested, RedUpAuto)
    static final Pose SHOOT_BOTTOM = redPose(56.8498, 28.9887, 90);
    static final Pose SHOOT_TOP = redPose(57.2592, 112.4669, 270);
    // pickups and park (RedUpAuto)
    static final Pose GARDEN = redPose(11.2818, 11.0146, 270);
    static final Pose LEFT_FLOWER = redPose(12.2347, 48.3443, 180);
    static final Pose TOP_FLOWER = redPose(45.6679, 129.8833, 90);
    static final Pose PARK = redPose(10.5668, 115.9821, 180);
    // cubic Bezier control points from auto/pathopt.py (collision-free with the real 18x18 footprint,
    // 60 in/s^2 accel/brake from the CAD mass model). Heading is ignored for control points.
    static final Pose[] UP_TO_BOTTOM = {redPose(56.6, 15.7, 0), redPose(56.7, 22.3, 0)};
    static final Pose[] DOWN_TO_TOP = {redPose(60.98, 134.93, 0), redPose(60.71, 133.31, 0)};
    static final Pose[] DOWN_TO_BOTTOM = {redPose(16.6, 103.78, 0), redPose(6.81, 29.25, 0)};
    static final Pose[] BOTTOM_TO_GARDEN = {redPose(57.17, 29.05, 0), redPose(11.28, 17.01, 0)};
    // FIXED Dec 6: was (48.38, 31.76), (3.91, 98.45), which passed 0.1 in from the hive frame leg with the exact
    // 18x18 footprint (found by tools/auto/verify_noflower.py). Same points as NoFlowerAutoBase.GARDEN_TO_S2: same time, 3.98 in clear.
    static final Pose[] GARDEN_TO_TOP = {redPose(45.55, 43.62, 0), redPose(1.64, 108.37, 0)};
    static final Pose[] TOP_TO_LEFT = {redPose(18.10, 117.80, 0), redPose(18.24, 48.34, 0)};
    static final Pose[] LEFT_TO_TOP = {redPose(15.45, 67.38, 0), redPose(25.05, 116.75, 0)};
    static final Pose[] TOP_TO_TOPFLOWER = {redPose(53.40, 118.27, 0), redPose(45.67, 117.88, 0)};
    static final Pose[] TOPFLOWER_TO_TOP = {redPose(49.53, 124.08, 0), redPose(53.40, 118.27, 0)};
    static final Pose[] TOP_TO_PARK = {redPose(34.01, 112.61, 0), redPose(48.82, 123.18, 0)};
    //endregion

    // Routine picker removed. Was: dpad up/down switched routines in init. Now: always the full route.
    // Why: the drive team should only have to place the robot and press play; a bumped dpad could
    // silently drop the auto to preload + park.

    private Follower follower;
    private CheckmateBot robot;
    private Catapult catapult;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private double startDelay = 0;
    private boolean parking = false;
    private boolean partnerMode = false;     // DOWN only
    private boolean toggleY = false;         // UP: leave TOP FLOWER; DOWN partner: also LEFT FLOWER

    //region field mirroring
    /** RED pose -> the pose for this alliance (blue = rotated 180 deg about the field center). */
    protected Pose forAlliance(Pose red) {
        if (isRed()) return red;
        return new Pose(144 - red.x(), 144 - red.y(), red.heading() + Math.PI);
    }
    /** The same rotation undoes itself, so it also turns a field pose back into RED coordinates. */
    private Pose toRed(Pose field) { return forAlliance(field); }
    //endregion

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Constants.savedPoseFromAuto = false;
        follower = Constants.create(hardwareMap);
        robot = new CheckmateBot(this);
        robot.showTelemetry = false;
        catapult = robot.catapult;
        Pose start = forAlliance(side() == Side.UP ? START_UP : START_DOWN);
        follower.setPose(start);
        follower.update();

        boolean pLeft = false, pRight = false, pX = false, pY = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_right && !pRight) startDelay = Math.min(10, startDelay + 1);
            if (gamepad1.dpad_left && !pLeft) startDelay = Math.max(0, startDelay - 1);
            if (gamepad1.x && !pX && side() == Side.DOWN) partnerMode = !partnerMode;
            if (gamepad1.y && !pY) toggleY = !toggleY;
            pLeft = gamepad1.dpad_left;
            pRight = gamepad1.dpad_right; pX = gamepad1.x; pY = gamepad1.y;

            telemetry.addData("Auto", "%s %s", isRed() ? "RED" : "BLUE", side());
            telemetry.addData("Start delay (dpad L/R)", "%.0f s", startDelay);
            if (side() == Side.DOWN) {
                telemetry.addData("X: mode", partnerMode
                        ? "PARTNER (partner tips first, I shoot at " + PARTNER_TIP_SECONDS + " s)" : "SOLO");
                if (partnerMode) telemetry.addData("Y: also LEFT FLOWER", toggleY);
            } else {
                telemetry.addData("Y: leave TOP FLOWER for partner", toggleY);
            }
            telemetry.addData("Catapult mode", Catapult.modeName());
            telemetry.addData("Place robot at", "x %.1f  y %.1f  facing %.0f deg  (4 POLLEN loaded)",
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
        follower.setPose(forAlliance(side() == Side.UP ? START_UP : START_DOWN));
        follower.update();

        Constants.savedIsRed = isRed();
        autoTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robot.updateVoltage();
            follower.update();
            if (!parking && autoTimer.seconds() >= AUTO_SECONDS - PARK_DRIVE_SECONDS) {
                Scheduler.reset();
                robot.setIntakePower(0);
                schedule(park());
            }
            Scheduler.execute();
            catapult.update();
            robot.updateIntake();   // intake pauses while the catapult fires/returns (CheckmateBot)

            Constants.savedPose = follower.pose();
            Constants.savedPoseFromAuto = true;

            telemetry.addData("Auto", "%s %s", isRed() ? "RED" : "BLUE", side());
            telemetry.addData("Time", "%.1f s%s", autoTimer.seconds(), parking ? "  (parking)" : "");
            telemetry.addData("Catapult", "%s  shots released: %d", catapult.status(), catapult.getReleaseCount());
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        robot.stopMechanisms();
    }

    private Command autoRoutine() {
        List<Command> steps = new ArrayList<>();
        steps.add(waitMs(startDelay * 1000));

        boolean downPartner = side() == Side.DOWN && partnerMode;
        if (downPartner) {
            // preload goes into the TOP cell, which is only up after the partner's tip 1
            steps.add(parallel(follow(follower, curve(START_DOWN, DOWN_TO_TOP, SHOOT_TOP, false)), catapult.homeCommand()));
            steps.add(waitUntil(() -> autoTimer.seconds() >= PARTNER_TIP_SECONDS));
            steps.add(shoot());
            steps.add(ifTime(topFlowerCycle()));
            if (toggleY) steps.add(ifTime(leftFlowerCycle()));
        } else {
            Pose[] firstLeg = side() == Side.UP ? UP_TO_BOTTOM : DOWN_TO_BOTTOM;
            Pose from = side() == Side.UP ? START_UP : START_DOWN;
            steps.add(parallel(follow(follower, curve(from, firstLeg, SHOOT_BOTTOM, true)), catapult.homeCommand()));
            steps.add(shoot());                                           // tip 1 (cell already has 3 NECTAR)
            steps.add(ifTime(gardenCycle()));
            steps.add(ifTime(leftFlowerCycle()));
            if (!(side() == Side.UP && toggleY)) steps.add(ifTime(topFlowerCycle()));
        }
        steps.add(park());
        return sequential(steps.toArray(new Command[0]));
    }

    // each cycle: pick up 4, drive to the top shooting spot, shoot
    private Command gardenCycle() {
        return sequential(pickup(curve(SHOOT_BOTTOM, BOTTOM_TO_GARDEN, GARDEN, true)),
                follow(follower, curve(GARDEN, GARDEN_TO_TOP, SHOOT_TOP, false)), shoot());
    }
    private Command leftFlowerCycle() {
        return lazy(() -> sequential(pickup(curveFromHere(TOP_TO_LEFT, LEFT_FLOWER)),
                follow(follower, curve(LEFT_FLOWER, LEFT_TO_TOP, SHOOT_TOP, true)), shoot()));
    }
    private Command topFlowerCycle() {
        return lazy(() -> sequential(pickup(curveFromHere(TOP_TO_TOPFLOWER, TOP_FLOWER)),
                follow(follower, curve(TOP_FLOWER, TOPFLOWER_TO_TOP, SHOOT_TOP, true)), shoot()));
    }

    /** Cycles after the first start at the top shooting spot; if we're somewhere else, use a straight line. */
    private Path curveFromHere(Pose[] ctrlFromTop, Pose redEnd) {
        Pose here = toRed(follower.pose());
        if (Math.hypot(here.x() - SHOOT_TOP.x(), here.y() - SHOOT_TOP.y()) < 3)
            return curve(SHOOT_TOP, ctrlFromTop, redEnd, true);
        return line(here, redEnd);
    }

    private Command shoot() {
        return race(catapult.fireCommand(), waitMs(SHOT_TIMEOUT_MS));
    }

    private Command pickup(Path approach) {
        return sequential(
                instant(() -> robot.setIntakePower(INTAKE_POWER)),
                follow(follower, approach),
                waitMs(INTAKE_DWELL_MS),
                instant(() -> robot.setIntakePower(0)));
    }

    private Command ifTime(Command cycle) {
        return lazy(() -> {
            double left = AUTO_SECONDS - autoTimer.seconds();
            if (parking || left < CYCLE_SECONDS + PARK_DRIVE_SECONDS) {
                parking = true;
                return instant(() -> { });
            }
            return cycle;
        });
    }

    /** Park in our LOADING ZONE from wherever the robot is (all math in RED coordinates). */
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
            Pose here = toRed(follower.pose());
            if (Math.hypot(SHOOT_TOP.x() - here.x(), SHOOT_TOP.y() - here.y()) < 3)
                return follow(follower, curve(here, TOP_TO_PARK, PARK, true));
            if (Math.hypot(PARK.x() - here.x(), PARK.y() - here.y()) < 0.5)
                return instant(() -> follower.hold(forAlliance(PARK)));
            if (here.x() > PARK_LANE_X + 6) {
                Pose lane = new Pose(PARK_LANE_X, here.y(), PARK.heading());
                return follow(follower, Paths.path(line(here, lane), line(lane, PARK)));
            }
            return follow(follower, line(here, PARK));
        });
    }

    /** Straight line between two RED poses, converted to this alliance. */
    private Path line(Pose redFrom, Pose redTo) {
        Pose a = forAlliance(redFrom), b = forAlliance(redTo);
        return Paths.line(a, b).linear(a, b);
    }

    /** Cubic Bezier between two RED poses with two RED control points, converted to this alliance. */
    private Path curve(Pose redFrom, Pose[] ctrl, Pose redTo, boolean turnAlongTheWay) {
        Pose a = forAlliance(redFrom), b = forAlliance(redTo);
        Path p = Paths.curve(a, forAlliance(ctrl[0]), forAlliance(ctrl[1]), b);
        return turnAlongTheWay ? p.linear(a, b) : p.constant(a);
    }
}
