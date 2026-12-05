package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;
import com.pedropathing.drivetrain.DrivePowers;

import org.firstinspires.ftc.teamcode.util.drive.DirectionalRateLimiter;
import org.firstinspires.ftc.teamcode.util.drive.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.mechanisms.Catapult;

/**
 * NEW FILE (Dec 4 2026, Claude). Competition teleop.
 *
 * Built from TestFinal (intake + catapult behavior) and DrivePedro (Pedro field-centric drive and
 * drive-to-shoot). Both were removed in the Dec 5 cleanup; they're still in git history if ever needed.
 * "TestFinal" / "RedUpAuto" below mean those old files (the poses here were copied from RedUpAuto).
 *
 * What's different from TestFinal, and why (each spot is also commented in the code):
 *   1. Drive: was robot-centric (robot.drive). Now Pedro field-centric with the corrected signs
 *      and a driver-forward offset. Why: plan items 11 and 15, plus the sign fix in DrivePedro.
 *   2. Two drivers: was everything on gamepad1. Now gamepad1 drives, gamepad2 runs intake and
 *      catapult. Why: you said you have two drivers, and it stops the driver juggling 10 buttons.
 *   3. Dpad live tuning: removed. Why: a driver could change a power mid-match by accident.
 *      The values are constants at the top of this file instead.
 *   4. Catapult release power: was 0.90. Now 1.00. Why: launch height goes with speed squared, so
 *      the last 10% of power is about 19% of the height, and the balls were falling short.
 *   5. Intake: was a 0.3 s outward pulse every time the trigger was pressed. Now it only reverses
 *      when the intake actually jams (current stays high). Why: the pulse spat balls back out
 *      on every press and wasted time.
 *   6. Park macro + match timer: new. Gamepad1 rumbles when it's time to park, B drives to the
 *      loading zone. Why: park is 5 points and half of the Swarm RP every match.
 *   7. Safe start pose: new. Uses the auto's saved pose only if an auto actually saved one.
 *   8. Loop: was robot.update() (voltage + IMU). Now robot.updateVoltage() only. Why: Pedro's
 *      Pinpoint already gives heading, and the extra IMU read slowed every loop.
 *   9. Drive feel: TestFinal's drive() capped power at 0.85, voltage-scaled it, and multiplied strafe
 *      by 1.3. Pedro's manual drive does none of that. DRIVE_SCALE = 0.85 keeps the same top speed;
 *      strafe will feel a bit different, so the drivers should try it before a match.
 *  10. CHANGED Dec 5: the catapult now runs through robot.catapult (mechanisms/Catapult, one class for teleop
 *      AND auto). Was: TestFinal's two-press A (hold, then fire), RB to drag the arm back down by hand,
 *      and a separate optional encoder mode. Now: ONE press of gp2 A = one shot, and the arm comes back
 *      down and holds by itself. Untuned it fires like TestFinal (0.9 for 0.25 s); once "Tune: Catapult AUTO" has run it
 *      or ENCODER (angle release, after tuning).
 *  11. ADDED Dec 5: fire-on-arrival. If gp2 presses A while gp1 is holding Y (driving to the shooting
 *      spot), the shot waits and fires the moment the robot arrives and stops. Neither driver times it.
 *  12. ADDED Dec 5: ready light. Gamepad 2 glows GREEN when the catapult is down and holding (safe to
 *      fire), RED while it's moving, and gives a short buzz when it becomes ready again.
 *
 * Controls
 *   Gamepad 1 (driver):
 *     Left stick       field-centric drive (stick up = away from the drivers)
 *     Right stick X    turn
 *     Right bumper     slow mode (hold)
 *     Y (hold)         auto-drive to the shooting spot for the selected cell (sticks cancel)
 *     B (hold 0.4 s)   auto-drive to park in the loading zone (sticks cancel)
 *     D-pad up/down    select which hive cell is up: FAR or NEAR (picks the shooting spot)
 *     Back             reset heading: press while the robot faces straight away from the drivers
 *   Gamepad 2 (operator):
 *     Right trigger    intake in (auto-reverses on a jam)     Left trigger   intake out
 *     A                FIRE (first press after START just loads/holds). Press it early: it fires
 *                      as soon as the arm is ready, or when gp1's Y drive arrives.
 *     Right bumper     manual catapult down (hold)            Left bumper    manual catapult up (hold)
 *                      (manual takes over; press A afterward to go back to automatic)
 *     Back             catapult e-stop (motors off)
 */
@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends LinearOpMode {

    //region constants
    private static final PoseFactory poses = PoseFactory.degrees();

    // FIXED Dec 5 2026 (Claude): was DRIVER_FORWARD_DEG = 90 (+y). Wrong: the Competition Manual puts the
    // RED ALLIANCE AREA on the LEFT wall (G304: columns A-C are red), so red drivers look toward +x = 0 deg.
    // With 90, stick-up drove toward the drivers' LEFT. Blue drivers stand on the right wall: 180 deg.
    // (Checked in Pedro's ManualDrive.fieldCentric: stick-up drives toward field angle DRIVER_FORWARD_DEG.)
    public static double RED_DRIVER_FORWARD_DEG = 0;
    private double driverForwardDeg() { return isRed ? RED_DRIVER_FORWARD_DEG : RED_DRIVER_FORWARD_DEG + 180; }
    public static double SLOW_MODE_SCALE = 0.4;
    // TestFinal drove through MecanumDrive.drive(), which capped power at maxDrivePower = 0.85.
    // Pedro's manual drive has no cap, so this keeps top speed the same as what the drivers practiced.
    public static double DRIVE_SCALE = 0.85;
    private static final double STICK_DEADBAND = 0.08;

    // ADDED Dec 4 2026 (Claude): anti-jerk drive ramp, same idea as TestFinal (see SlewRateLimiter.java).
    // Was: stick -> follower.manual() directly; releasing the stick stopped the robot in one loop and,
    //      with Pedro's manualBrakeMode = true (BRAKE), the robot pitched forward.
    // Now: forward/strafe can only drop DRIVE_DECEL per second (~0.3 s from full to stopped).
    //      Lower DECEL if it still jerks, raise both if it feels sluggish, 100 = off.
    // CHANGED Dec 5 2026 (Claude), from the CAD mass model (auto/massmodel.py, DirectionalRateLimiter.java):
    // Was: DRIVE_DECEL = 3.0/s in stick space. At full speed that's ~155 in/s^2 of braking, right at this
    //      robot's tip point toward the intake (~147 in/s^2; battery is under the catapult motors).
    // Now: the ramp is applied in the ROBOT frame (after the field-centric rotation), and only acceleration
    //      toward the robot's BACK is gentle (that's the tipping direction):
    //        TOWARD_BACK_RATE  1.0/s  (~60 in/s^2): braking while driving intake-first / starting rear-first
    //        TOWARD_FRONT_RATE 2.5/s  (~150 in/s^2): the robot can take ~1.2 g this way
    //        STRAFE_RATE       2.3/s  (~120 in/s^2): sideways tip is ~1.36 g, mecanum strafe slips first
    //      Full speed intake-first to stopped now takes ~0.85 s. Still pitching? lower TOWARD_BACK_RATE.
    public static double TOWARD_FRONT_RATE = 2.5;
    public static double TOWARD_BACK_RATE = 1.0;
    public static double STRAFE_RATE = 2.3;
    public static double TURN_ACCEL = 6.0;
    public static double TURN_DECEL = 5.0;
    private final DirectionalRateLimiter forwardRamp = new DirectionalRateLimiter(TOWARD_FRONT_RATE, TOWARD_BACK_RATE);
    private final DirectionalRateLimiter strafeRamp = new DirectionalRateLimiter(STRAFE_RATE, STRAFE_RATE);
    private final SlewRateLimiter turnRamp = new SlewRateLimiter(TURN_ACCEL, TURN_DECEL);

    // poses taken from RedUpAuto (shooting spots and final park pose)
    public static Pose DEFAULT_START_POSE = poses.of(56, 9.0623, 90);       // RedUpAuto start
    public static Pose SHOOT_POSE_NEAR = poses.of(56.8498, 28.9887, 90);    // RedUpAuto path1 end
    public static Pose SHOOT_POSE_FAR = poses.of(57.2592, 112.4669, 270);   // RedUpAuto point4
    public static Pose PARK_POSE = poses.of(10.5668, 115.9821, 180);        // RedUpAuto point11 (final park)

    // match timing: teleop is 2:00. Rumble when it's time to drive to park.
    public static double TELEOP_SECONDS = 120;
    public static double PARK_WARNING_SECONDS = 12;   // set from "Tune: Pedro Path Check" PARK runs + buffer

    // intake (same 0.70 power as TestFinal)
    public static double INTAKE_POWER = 0.70;
    public static double JAM_CURRENT_AMPS = 5.0;      // set from "Tune: Intake Jam"
    public static double JAM_TIME = 0.15;             // seconds over the limit before it counts as a jam
    public static double JAM_REVERSE_TIME = 0.30;     // seconds to run backward to clear it
    public static double CURRENT_READ_INTERVAL = 0.05;
    public static double JAM_IGNORE_TIME = 0.3;       // ignore the motor's start-up current spike after starting/clearing
    private static final double TRIGGER_DEADBAND = 0.05;

    // catapult: all shot numbers live in mechanisms/Catapult (header item 10)
    public static double CATAPULT_MANUAL_POWER = 0.90;   // same as TestFinal catapultPower, manual RB/LB only
    public static double HOLD_WARNING_SECONDS = 15;      // TIMED mode holds at 0.9: warn if that runs long
    public static double ARRIVAL_SPEED = 2.0;            // in/s: "stopped" for fire-on-arrival
    //endregion

    private enum DriveMode { MANUAL, TO_SHOOT, TO_PARK }

    private CheckmateBot robot;
    private Follower follower;
    private Catapult catapult;   // = robot.catapult

    private DriveMode driveMode = DriveMode.MANUAL;
    private boolean farCellSelected = false;
    // ADDED Dec 5 2026: alliance. Taken from the auto that ran (Constants.savedIsRed); can be changed in
    // INIT with gp1 X = red, gp1 B = blue. Blue uses the red poses rotated 180 deg about the field center.
    private boolean isRed = true;
    private Pose forAlliance(Pose red) {
        return isRed ? red : new Pose(144 - red.x(), 144 - red.y(), red.heading() + Math.PI);
    }
    private boolean usedAutoPose = false;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private boolean parkWarningGiven = false;

    // intake jam detection
    private final ElapsedTime currentTimer = new ElapsedTime();
    private final ElapsedTime jamTimer = new ElapsedTime();
    private final ElapsedTime reverseTimer = new ElapsedTime();
    private double intakeCurrent = 0;
    private boolean overCurrent = false;
    private boolean clearingJam = false;
    private int jamCount = 0;
    private boolean wasIntaking = false;
    private final ElapsedTime ignoreTimer = new ElapsedTime();

    // catapult
    private boolean manualCatapult = false;
    private boolean fireOnArrival = false;
    private boolean wasReady = false;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private boolean holdWarned = false;

    // edge detection, same style as TestFinal
    private boolean prevUp1, prevDown1, prevBack1;
    private final ElapsedTime parkHoldTimer = new ElapsedTime();
    public static double PARK_HOLD_SECONDS = 0.4;   // B must be held this long, so a bumped button can't send the robot to park
    private boolean prevA2, prevB2, prevBack2;

    @Override
    public void runOpMode() {
        robot = new CheckmateBot(this);
        robot.showTelemetry = false;
        follower = Constants.create(hardwareMap);
        catapult = robot.catapult;   // header item 10

        // ADDED: only trust the saved pose if an auto really saved one (see Constants.savedPoseFromAuto)
        usedAutoPose = Constants.savedPoseFromAuto;
        isRed = !usedAutoPose || Constants.savedIsRed;      // ADDED Dec 5
        follower.setPose(usedAutoPose ? Constants.savedPose : forAlliance(DEFAULT_START_POSE));
        // The flag is NOT cleared here, so re-initing teleop (gamepad mix-up) keeps the auto pose.
        // The teleop loop keeps savedPose current, and every auto resets the flag at its own init.

        telemetry.addLine("Main TeleOp ready");
        telemetry.addLine(usedAutoPose
                ? "Using the pose saved by the auto."
                : "No auto pose: put the robot at the Up auto start (bottom wall x56, facing the hive), or press gp1 BACK when it faces straight away from the drivers.");
        telemetry.addLine("Gamepad 1 = DRIVER, gamepad 2 = INTAKE + CATAPULT. Check both are assigned.");
        telemetry.addData("Catapult mode", Catapult.modeName() + "  (gp2 A after START loads it)");
        telemetry.update();

        // ADDED Dec 5: alliance pick during INIT (only matters when no auto ran first)
        while (opModeInInit()) {
            if (gamepad1.x && !isRed) { isRed = true; if (!usedAutoPose) follower.setPose(forAlliance(DEFAULT_START_POSE)); }
            if (gamepad1.b && isRed) { isRed = false; if (!usedAutoPose) follower.setPose(forAlliance(DEFAULT_START_POSE)); }
            telemetry.addData("Alliance (gp1 X red / B blue)", isRed ? "RED" : "BLUE");
            telemetry.addData("Pose", usedAutoPose ? "from the auto" : "default start (put the robot at the Up auto start)");
            telemetry.update();
        }

        waitForStart();
        matchTimer.reset();
        loopTimer.reset();

        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            // CHANGED vs TestFinal: was robot.update(), now updateVoltage() (header item 8)
            robot.updateVoltage();
            follower.update();

            controlDrive(gamepad1);
            controlMatchTimer(gamepad1);
            controlIntake(gamepad2);
            controlCatapult(gamepad2);   // CHANGED Dec 5: one catapult path (header item 10)

            // keep the latest pose saved in case the next OpMode wants it
            Constants.savedPose = follower.pose();

            displayTelemetry();
        }

        follower.stop();
        robot.stopMechanisms();
    }

    //region drive (gamepad1)
    private void controlDrive(Gamepad gamepad) {
        boolean sticksActive = Math.abs(gamepad.left_stick_x) > STICK_DEADBAND
                || Math.abs(gamepad.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad.right_stick_x) > STICK_DEADBAND;

        if (gamepad.dpad_up && !prevUp1) farCellSelected = true;
        if (gamepad.dpad_down && !prevDown1) farCellSelected = false;

        // reset heading: the driver points the robot straight away from the drivers and presses back
        if (gamepad.back && !prevBack1) {
            Pose pose = follower.pose();
            follower.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(driverForwardDeg())));
        }

        // auto-drive to the shooting spot while Y is held
        if (gamepad.y && driveMode == DriveMode.MANUAL && !sticksActive) {
            startPathTo(forAlliance(farCellSelected ? SHOOT_POSE_FAR : SHOOT_POSE_NEAR));
            driveMode = DriveMode.TO_SHOOT;
        }
        // park macro: hold B for PARK_HOLD_SECONDS
        if (!gamepad.b) parkHoldTimer.reset();
        if (gamepad.b && driveMode != DriveMode.TO_PARK && !sticksActive
                && parkHoldTimer.seconds() >= PARK_HOLD_SECONDS) {
            startParkPath();
            driveMode = DriveMode.TO_PARK;
        }

        switch (driveMode) {
            case MANUAL:
                double scale = DRIVE_SCALE * (gamepad.right_bumper ? SLOW_MODE_SCALE : 1.0);
                // CHANGED vs TestFinal: was robot.drive(throttle, strafe, rotate) (robot-centric).
                // Now Pedro field-centric. The X axes are negated because in Pedro + strafe = left
                // and + turn = counterclockwise. The offset makes stick-up = away from the drivers.
                // CHANGED Dec 5 2026: was ramped in stick space BEFORE the field-centric rotation. Now the
                // rotation happens first, and the ramps act on the ROBOT-frame powers, so "toward the back
                // of the robot" is known no matter which way it's facing (see the rates above).
                DrivePowers wanted = ManualDrive.fieldCentric(
                        -gamepad.left_stick_y * scale,
                        -gamepad.left_stick_x * scale,
                        -gamepad.right_stick_x * scale,
                        follower.pose().heading(),
                        -Math.toRadians(driverForwardDeg()));
                follower.manual(
                        forwardRamp.calculate(wanted.forward()),
                        strafeRamp.calculate(wanted.strafe()),
                        turnRamp.calculate(wanted.turn()));
                break;
            case TO_SHOOT:
                resetRamps(); // ADDED Dec 4: Pedro is driving; when the driver takes over, ramps start from 0
                // letting go of Y or touching a stick gives control straight back to the driver
                if (!gamepad.y || sticksActive) driveMode = DriveMode.MANUAL;
                break;
            case TO_PARK:
                resetRamps(); // ADDED Dec 4: same as TO_SHOOT
                if (sticksActive) driveMode = DriveMode.MANUAL;
                break;
        }

        prevUp1 = gamepad.dpad_up; prevDown1 = gamepad.dpad_down;
        prevBack1 = gamepad.back;
    }

    // Park goes along the left side like RedUpAuto did, not diagonally across the field:
    // first over to PARK_LANE_X at the current y, then up to PARK_POSE.
    public static double PARK_LANE_X = 26.7;   // RedUpAuto point3 x

    private void startParkPath() {
        // CHANGED Dec 5: the lane math is done in RED coordinates (forAlliance() is its own inverse), then converted
        Pose here = forAlliance(follower.pose());
        if (here.x() > PARK_LANE_X + 6) {
            Pose lane = forAlliance(new Pose(PARK_LANE_X, here.y(), PARK_POSE.heading()));
            Pose start = follower.pose(), park = forAlliance(PARK_POSE);
            follower.follow(com.pedropathing.api.Paths.path(
                    line(start, lane).linear(start, lane),
                    line(lane, park).linear(lane, park)));
        } else {
            startPathTo(forAlliance(PARK_POSE));
        }
    }

    /** A zero-length line isn't a valid Pedro path, so if we're already there just hold. */
    private void startPathTo(Pose target) {
        Pose start = follower.pose();
        if (Math.hypot(target.x() - start.x(), target.y() - start.y()) < 0.5) {
            follower.hold(target);
        } else {
            follower.follow(line(start, target).linear(start, target));
        }
    }
    //endregion

    //region match timer (gamepad1)
    private void controlMatchTimer(Gamepad gamepad) {
        // ADDED: one long rumble when it's time to go park (header item 6)
        double left = TELEOP_SECONDS - matchTimer.seconds();
        if (!parkWarningGiven && left <= PARK_WARNING_SECONDS) {
            gamepad.rumble(1000);
            parkWarningGiven = true;
        }
    }
    //endregion

    //region intake (gamepad2)
    private void controlIntake(Gamepad gamepad) {
        boolean inActive = gamepad.right_trigger > TRIGGER_DEADBAND;
        boolean outActive = gamepad.left_trigger > TRIGGER_DEADBAND;

        // current reads aren't in the bulk read, so only read every CURRENT_READ_INTERVAL
        if (inActive && currentTimer.seconds() >= CURRENT_READ_INTERVAL) {
            currentTimer.reset();
            intakeCurrent = Math.max(robot.intakeLeft.getCurrent(CurrentUnit.AMPS),
                    robot.intakeRight.getCurrent(CurrentUnit.AMPS));
        }

        // CHANGED vs TestFinal: was a 0.3 s outward pulse on every right-trigger press.
        // Now it only reverses when the current stays over JAM_CURRENT_AMPS for JAM_TIME (header item 5).
        if (inActive && !wasIntaking) ignoreTimer.reset();
        wasIntaking = inActive;
        if (inActive && !clearingJam && ignoreTimer.seconds() > JAM_IGNORE_TIME) {
            if (intakeCurrent > JAM_CURRENT_AMPS) {
                if (!overCurrent) { overCurrent = true; jamTimer.reset(); }
                if (jamTimer.seconds() >= JAM_TIME) {
                    clearingJam = true;
                    reverseTimer.reset();
                    jamCount++;
                }
            } else {
                overCurrent = false;
            }
        }
        if (clearingJam && reverseTimer.seconds() >= JAM_REVERSE_TIME) {
            clearingJam = false;
            overCurrent = false;
            intakeCurrent = 0;
            ignoreTimer.reset();   // the restart after clearing also spikes
        }
        if (!inActive) {
            clearingJam = false;
            overCurrent = false;
        }

        double power = 0;
        if (outActive) power = -gamepad.left_trigger * INTAKE_POWER;
        else if (clearingJam) power = -INTAKE_POWER;
        else if (inActive) power = gamepad.right_trigger * INTAKE_POWER;
        robot.setIntakePower(power);
    }
    //endregion

    //region catapult (gamepad2)
    // CHANGED Dec 5 (header items 10-12). Was TestFinal's: A toggles hold / fire, RB/LB drag the arm,
    // power picked here every loop. Now the controller does the shot; this only reads buttons.
    private void controlCatapult(Gamepad gamepad) {
        Catapult.State state = catapult.state();

        // e-stop
        if (gamepad.back && !prevBack2) {
            catapult.relax();
            fireOnArrival = false;
        }

        // manual override (jams): RB down, LB up. The controller is switched off while it's used.
        if (gamepad.right_bumper || gamepad.left_bumper) {
            if (!manualCatapult) { catapult.relax(); manualCatapult = true; fireOnArrival = false; }
            robot.setCatapultPower(gamepad.right_bumper ? CATAPULT_MANUAL_POWER : -CATAPULT_MANUAL_POWER);
        } else if (manualCatapult) {
            robot.setCatapultPower(0);   // stays off until A is pressed (brake mode holds it)
        }

        if (gamepad.a && !prevA2) {
            manualCatapult = false;
            if (state == Catapult.State.IDLE || state == Catapult.State.ERROR) {
                catapult.home();                           // first press: home + hold
            } else if (driveMode == DriveMode.TO_SHOOT) {
                fireOnArrival = true;                      // fire when gp1's Y drive arrives
            } else {
                catapult.queueFire();                      // fires now, or the moment the arm is back
            }
        }

        // fire-on-arrival: the drive macro finished (or was cancelled by the driver: then don't fire)
        if (fireOnArrival) {
            if (driveMode != DriveMode.TO_SHOOT) {
                fireOnArrival = false;
                gamepad.rumble(150);                       // tells gp2 the queued shot was dropped
            } else if (!follower.isBusy() && Math.hypot(follower.velocity().vx, follower.velocity().vy) < ARRIVAL_SPEED) {
                catapult.queueFire();
                fireOnArrival = false;
            }
        }

        if (!manualCatapult) catapult.update();

        // ready light + buzz (header item 12)
        boolean ready = catapult.isReady();
        gamepad.setLedColor(ready ? 0 : 1, ready ? 1 : 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        if (ready && !wasReady) { gamepad.rumble(120); holdTimer.reset(); holdWarned = false; }
        wasReady = ready;

        // TIMED mode stalls the motors at 0.9 while holding: buzz if that goes on too long
        if (ready && Catapult.LEGACY_TIMED
                && !holdWarned && holdTimer.seconds() > HOLD_WARNING_SECONDS) {
            gamepad.rumble(500);
            holdWarned = true;
        }

        prevA2 = gamepad.a; prevB2 = gamepad.b; prevBack2 = gamepad.back;
    }
    //endregion

    private void displayTelemetry() {
        Pose pose = follower.pose();
        double left = Math.max(0, TELEOP_SECONDS - matchTimer.seconds());

        telemetry.addData("Time left", "%.0f s%s", left, left <= PARK_WARNING_SECONDS ? "  >>> PARK (gp1 B) <<<" : "");
        telemetry.addData("Cell selected (gp1 dpad)", farCellSelected ? "FAR" : "NEAR");
        telemetry.addData("Drive", driveMode);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f%s", pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                usedAutoPose ? "" : "  (no auto pose)");

        telemetry.addData("Catapult", "%s  %s%s", Catapult.modeName(), manualCatapult ? "MANUAL" : catapult.status(),
                fireOnArrival ? "  (fires on arrival)" : catapult.isFireQueued() ? "  (shot queued)" : "");
        telemetry.addData("Intake", "%s  %.1f A  jams cleared: %d",
                clearingJam ? "CLEARING JAM" : "", intakeCurrent, jamCount);
        telemetry.addData("Voltage", "%.2f V", robot.controlHubVoltage);
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.update();
    }

    // ADDED Dec 4 2026: zero the drive ramps so manual control never resumes with a stale speed
    private void resetRamps() {
        forwardRamp.reset(0);
        strafeRamp.reset(0);
        turnRamp.reset(0);
    }
}
