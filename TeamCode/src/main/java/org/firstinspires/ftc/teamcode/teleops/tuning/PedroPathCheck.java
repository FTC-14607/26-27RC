package org.firstinspires.ftc.teamcode.teleops.tuning;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.logging.CsvLogger;

/**
 * Checks the existing Pedro tune instead of re-tuning blind, and times the park drive.
 * Every run logs pose vs path every loop and a one-line summary (max error, end error, time).
 *
 * SETUP: place the robot at START (x=56, y=8, facing 90 deg) before pressing INIT.
 * Leave about 5 ft of clear space in front of and to the side of the robot.
 *
 * Controls (gamepad1):
 *   D-pad left/right  choose the test
 *   A                 run the test from wherever the robot is now
 *   B                 stop (back to manual drive)
 *   Sticks            field-centric drive to reposition between runs (cancels a running test)
 *
 * Tests:
 *   FORWARD    48 in straight ahead, then back           -> translational + drive tune
 *   STRAFE     36 in to the left, then back              -> lateral tune
 *   TURN       spin 180 in place, then back              -> heading tune
 *   SQUARE     24 in square while holding heading        -> everything at once
 *   PARK       from here to PARK_POSE, timed             -> sets the park warning time
 *
 * Good tune: end error under ~1 in, max error under ~2 in, no oscillation at the end.
 */
@TeleOp(name = "Tune: Pedro Path Check", group = "Tuning")
public class PedroPathCheck extends LinearOpMode {

    //region setup constants
    private static final PoseFactory p = PoseFactory.degrees();
    public static Pose START_POSE = p.of(56, 8, 90);
    public static Pose PARK_POSE = p.of(10.5668, 115.9821, 180);   // same park spot as MainTeleOp / the autos (red loading zone)
    public static double FORWARD_DISTANCE = 48;
    public static double STRAFE_DISTANCE = 36;
    public static double SQUARE_SIDE = 24;
    public static double SETTLE_TIME = 0.5;                    // seconds of holding at the end before measuring
    public static double TURN_DONE_DEG = 2.0;
    public static double TURN_TIMEOUT = 3.0;
    public static double VOLTAGE_READ_INTERVAL = 0.25;        // voltage reads aren't bulk-cached, so not every loop
    public static double DRIVER_FORWARD_DEG = 0;              // red drivers stand on the left wall, so away = +x = 0 deg (same fix as MainTeleOp)
    private static final double STICK_DEADBAND = 0.08;
    //endregion

    private enum Test { FORWARD, STRAFE, TURN, SQUARE, PARK }
    private enum RunState { IDLE, FOLLOWING, SETTLING }

    private Follower follower;
    private VoltageSensor voltageSensor;
    private CsvLogger traceLog, summaryLog;

    private Test test = Test.FORWARD;
    private RunState runState = RunState.IDLE;
    private Pose[] legTargets = new Pose[0];
    private int legIndex = 0;
    private int runNumber = 0;
    private double maxError = 0;
    private String lastSummary = "";
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private double followSeconds = 0;
    private double summaryStartVoltage = 0;
    private double voltage = 0;
    private boolean turnLeg = false;
    private final ElapsedTime legTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private boolean prevA, prevB, prevLeft, prevRight;

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        voltage = voltageSensor.getVoltage();

        traceLog = new CsvLogger("path_trace",
                "time_s", "run", "test", "leg", "x", "y", "heading_deg",
                "closest_x", "closest_y", "closest_heading_deg", "cross_track_in", "heading_err_deg",
                "completion", "voltage", "loop_ms");
        summaryLog = new CsvLogger("path_summary",
                "run", "test", "follow_s", "max_error_in", "end_error_in", "end_heading_err_deg", "start_voltage");

        telemetry.addLine("Pedro Path Check ready. Robot at x=56 y=8 facing 90 before INIT.");
        telemetry.addData("Log", traceLog.isOpen() ? traceLog.getFileName() : "NOT OPEN (check SD)");
        telemetry.update();

        waitForStart();
        // Set the start pose again after START (Pedro's own Tests do the same), in case the one at INIT didn't stick.
        // If the heading were left at 0 instead of 90, field-centric stick-up would drive the robot forward.
        follower.setPose(START_POSE);
        follower.update();
        matchTimer.reset();
        loopTimer.reset();

        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            follower.update();
            if (voltageTimer.seconds() >= VOLTAGE_READ_INTERVAL) {
                voltage = voltageSensor.getVoltage();
                voltageTimer.reset();
            }

            controlTests(gamepad1);
            updateRun();
            displayTelemetry();
        }

        follower.stop();
        traceLog.close();
        summaryLog.close();
    }

    private void controlTests(Gamepad gamepad) {
        Test[] tests = Test.values();
        if (runState == RunState.IDLE) {
            if (gamepad.dpad_right && !prevRight) test = tests[(test.ordinal() + 1) % tests.length];
            if (gamepad.dpad_left && !prevLeft) test = tests[(test.ordinal() + tests.length - 1) % tests.length];
            if (gamepad.a && !prevA) startRun();
        }
        if (gamepad.b && !prevB) stopRun("stopped by driver");

        boolean sticksActive = Math.abs(gamepad.left_stick_x) > STICK_DEADBAND
                || Math.abs(gamepad.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad.right_stick_x) > STICK_DEADBAND;
        if (runState != RunState.IDLE && sticksActive) stopRun("cancelled by sticks");
        if (runState == RunState.IDLE) {
            // Pedro: + strafe = left, + turn = counterclockwise, so the X axes are negated
            follower.manual(ManualDrive.fieldCentric(
                    -gamepad.left_stick_y, -gamepad.left_stick_x, -gamepad.right_stick_x,
                    follower.pose().heading(), -Math.toRadians(DRIVER_FORWARD_DEG)));
        }

        prevA = gamepad.a; prevB = gamepad.b; prevLeft = gamepad.dpad_left; prevRight = gamepad.dpad_right;
    }

    private void startRun() {
        Pose start = follower.pose();
        double h = start.heading();
        switch (test) {
            case FORWARD:
                legTargets = new Pose[]{ offset(start, FORWARD_DISTANCE, 0, 0), start };
                break;
            case STRAFE:
                legTargets = new Pose[]{ offset(start, 0, STRAFE_DISTANCE, 0), start };
                break;
            case TURN:
                legTargets = new Pose[]{ start.withHeading(h + Math.PI), start };
                break;
            case SQUARE:
                legTargets = new Pose[]{
                        offset(start, SQUARE_SIDE, 0, 0),
                        offset(start, SQUARE_SIDE, SQUARE_SIDE, 0),
                        offset(start, 0, SQUARE_SIDE, 0),
                        start };
                break;
            case PARK:
                legTargets = new Pose[]{ PARK_POSE };
                break;
        }
        runNumber++;
        legIndex = 0;
        maxError = 0;
        runTimer.reset();
        startLeg(start);
        runState = RunState.FOLLOWING;
        summaryStartVoltage = voltage;
    }

    private void startLeg(Pose from) {
        Pose to = legTargets[legIndex];
        legTimer.reset();
        // a zero-length line (turn in place) isn't a valid path, so turn legs use hold instead
        turnLeg = Math.hypot(to.x() - from.x(), to.y() - from.y()) < 0.5;
        if (turnLeg) {
            follower.hold(to);
        } else {
            Path path = line(from, to).linear(from, to);
            follower.follow(path);
        }
    }

    private boolean legDone(Pose pose, Pose target) {
        if (!turnLeg) return !follower.isBusy();
        double headingErr = Math.abs(Math.toDegrees(wrap(target.heading() - pose.heading())));
        return headingErr < TURN_DONE_DEG || legTimer.seconds() > TURN_TIMEOUT;
    }

    private void updateRun() {
        if (runState == RunState.IDLE) return;

        Pose pose = follower.pose();
        Pose target = legTargets[legIndex];
        double crossTrack;
        double headingErr;
        Pose closest = pose;
        // closestPose() is null until the follower has run one update on the new path
        Pose followerClosest = follower.following() ? follower.closestPose() : null;
        if (runState == RunState.FOLLOWING && followerClosest != null && !turnLeg) {
            closest = followerClosest;
            crossTrack = Math.hypot(pose.x() - closest.x(), pose.y() - closest.y());
            headingErr = Math.toDegrees(wrap(closest.heading() - pose.heading()));
        } else {
            crossTrack = Math.hypot(pose.x() - target.x(), pose.y() - target.y());
            headingErr = Math.toDegrees(wrap(target.heading() - pose.heading()));
        }
        maxError = Math.max(maxError, crossTrack);

        traceLog.log(matchTimer.seconds(), runNumber, test.name(), legIndex,
                pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                closest.x(), closest.y(), Math.toDegrees(closest.heading()), crossTrack, headingErr,
                follower.following() ? follower.completion() : 1.0, voltage, loopMs);

        switch (runState) {
            case FOLLOWING:
                if (legDone(pose, target)) {
                    if (legIndex == legTargets.length - 1) {
                        followSeconds = runTimer.seconds();
                        follower.hold(target);
                        settleTimer.reset();
                        runState = RunState.SETTLING;
                    } else {
                        legIndex++;
                        startLeg(pose);
                    }
                }
                break;
            case SETTLING:
                if (settleTimer.seconds() >= SETTLE_TIME) {
                    double endError = Math.hypot(pose.x() - target.x(), pose.y() - target.y());
                    double endHeadingErr = Math.toDegrees(wrap(target.heading() - pose.heading()));
                    summaryLog.log(runNumber, test.name(), followSeconds, maxError, endError,
                            endHeadingErr, summaryStartVoltage);
                    summaryLog.flush();
                    traceLog.flush();
                    lastSummary = String.format("Run %d %s: %.2fs, max %.2f in, end %.2f in, heading %.1f deg",
                            runNumber, test.name(), followSeconds, maxError, endError, endHeadingErr);
                    runState = RunState.IDLE;
                }
                break;
            default:
                break;
        }
    }

    private void stopRun(String reason) {
        if (runState == RunState.IDLE) return;
        follower.stop();
        runState = RunState.IDLE;
        lastSummary = "Run " + runNumber + " " + reason + " (not saved to summary)";
    }

    /** Moves a pose forward/left in its own frame and adds a heading change (radians). */
    private static Pose offset(Pose pose, double forward, double left, double headingChange) {
        double h = pose.heading();
        return new Pose(pose.x() + forward * Math.cos(h) - left * Math.sin(h),
                pose.y() + forward * Math.sin(h) + left * Math.cos(h),
                h + headingChange);
    }

    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }

    private void displayTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Test (dpad L/R)", test);
        telemetry.addData("State", runState + (runState != RunState.IDLE ? "  leg " + (legIndex + 1) + "/" + legTargets.length : ""));
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Max error this run", "%.2f in", maxError);
        if (!lastSummary.isEmpty()) telemetry.addLine(lastSummary);
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.addData("Log", "%s", traceLog.getFileName());
        telemetry.addLine("A run | B stop | sticks reposition");
        telemetry.update();
    }
}
