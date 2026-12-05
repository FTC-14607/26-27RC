package org.firstinspires.ftc.teamcode.teleops.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;

/**
 * Drive the robot and run the intake + catapult, with live-adjustable powers.
 *
 * Controls (gamepad1):
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Right trigger       intake in   (proportional)
 *   Left trigger        intake out  (proportional)
 *   Right bumper (hold) catapult down (loading position)
 *   Left bumper  (hold) catapult up (also cancels hold)
 *   A                   1st press: hold the catapult down at the lower hold power
 *                       2nd press: release - drive the catapult up (reverse) at the release
 *                                  power for the release time, then stop
 *                       (left bumper also cancels the hold; any bumper cancels a release)
 *   D-pad left / right  choose which setting to edit
 *                       (Drive / Intake / Catapult / Hold / Release power / Release time)
 *   D-pad up / down     edit selected setting by +/- 0.05 (power, or seconds for release time)
 *   Back                reset catapult encoders
 */
@TeleOp(name = "Robot Test", group = "Test")
public class RobotTest extends LinearOpMode {

    private static final double STEP = 0.05;
    private static final double TRIGGER_DEADBAND = 0.05;

    private enum Setting { DRIVE, INTAKE, CATAPULT, HOLD, RELEASE_POWER, RELEASE_TIME }

    @Override
    public void runOpMode() {
        CheckmateBot robot = new CheckmateBot(this);
        robot.showTelemetry = false; // keep the screen readable; we print our own drive info

        double intakePower = 1.0;
        double catapultPower = 0.3; // start low until you know how the catapult behaves
        double holdPower = 0.1;     // just enough to keep the catapult down with balls loaded
        double releasePower = 0.5;  // reverse power used when A releases the hold
        double releaseTime = 0.25;  // seconds to run in reverse after release
        boolean holding = false;
        boolean releasing = false;
        ElapsedTime releaseTimer = new ElapsedTime();
        Setting setting = Setting.DRIVE;

        telemetry.addLine("Robot Test initialized. Waiting for start...");
        telemetry.update();

        waitForStart();

        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false, prevBack = false, prevA = false;

        while (opModeIsActive()) {
            robot.update();

            // ---------- Power adjustment (edge-triggered) ----------
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean back = gamepad1.back;
            boolean a = gamepad1.a;
            Setting[] settings = Setting.values();

            if (right && !prevRight) setting = settings[(setting.ordinal() + 1) % settings.length];
            if (left && !prevLeft)   setting = settings[(setting.ordinal() + settings.length - 1) % settings.length];

            double delta = (up && !prevUp ? STEP : 0) - (down && !prevDown ? STEP : 0);
            if (delta != 0) {
                switch (setting) {
                    case DRIVE:    robot.maxDrivePower = clipPower(robot.maxDrivePower + delta); break;
                    case INTAKE:   intakePower         = clipPower(intakePower + delta);         break;
                    case CATAPULT: catapultPower       = clipPower(catapultPower + delta);       break;
                    case HOLD:     holdPower           = clipPower(holdPower + delta);           break;
                    case RELEASE_POWER: releasePower   = clipPower(releasePower + delta);        break;
                    case RELEASE_TIME:  releaseTime    = clipPower(releaseTime + delta);         break;
                }
            }
            if (back && !prevBack) robot.resetCatapultEncoders();
            if (a && !prevA) {
                if (holding) {
                    // release: reverse the catapult instead of just cutting power
                    holding = false;
                    releasing = true;
                    releaseTimer.reset();
                } else {
                    holding = true;
                    releasing = false;
                }
            }

            prevUp = up; prevDown = down; prevLeft = left; prevRight = right; prevBack = back; prevA = a;

            // ---------- Drive ----------
            double throttle = -gamepad1.left_stick_y;
            double strafe   =  gamepad1.left_stick_x;
            double rotate   =  gamepad1.right_stick_x;
            robot.drive(throttle, strafe, rotate);

            // ---------- Intake ----------
            double intakeInput = gamepad1.right_trigger - gamepad1.left_trigger;
            double intakeOut = Math.abs(intakeInput) > TRIGGER_DEADBAND ? intakeInput * intakePower : 0;
            robot.setIntakePower(intakeOut);

            // ---------- Catapult ----------
            if (gamepad1.left_bumper) holding = false; // driving it up always releases the hold
            if (gamepad1.left_bumper || gamepad1.right_bumper) releasing = false; // manual control wins
            if (releasing && releaseTimer.seconds() >= releaseTime) releasing = false;

            double catapultOut = 0;
            if (gamepad1.right_bumper)     catapultOut =  catapultPower;
            else if (gamepad1.left_bumper) catapultOut = -catapultPower;
            else if (releasing)            catapultOut = -releasePower;
            else if (holding)              catapultOut =  holdPower;
            robot.setCatapultPower(catapultOut);

            // ---------- Telemetry ----------
            telemetry.addLine("=== Power Settings (dpad L/R select, U/D edit) ===");
            telemetry.addLine(mark(setting, Setting.DRIVE)    + String.format("Drive max:  %.2f", robot.maxDrivePower));
            telemetry.addLine(mark(setting, Setting.INTAKE)   + String.format("Intake:     %.2f", intakePower));
            telemetry.addLine(mark(setting, Setting.CATAPULT) + String.format("Catapult:   %.2f", catapultPower));
            telemetry.addLine(mark(setting, Setting.HOLD)     + String.format("Hold:       %.2f", holdPower));
            telemetry.addLine(mark(setting, Setting.RELEASE_POWER) + String.format("Release:    %.2f", releasePower));
            telemetry.addLine(mark(setting, Setting.RELEASE_TIME)  + String.format("Release t:  %.2fs", releaseTime));

            telemetry.addLine();
            telemetry.addLine("=== Drive ===");
            telemetry.addData("Inputs (t,s,r)", "%5.2f | %5.2f | %5.2f", throttle, strafe, rotate);
            telemetry.addData("Voltage", "%.2fV", robot.controlHubVoltage);
            telemetry.addData("Heading", "%.1f°", robot.orientation.getYaw());

            telemetry.addLine();
            telemetry.addLine("=== Intake ===");
            telemetry.addData("Power", "%.2f  (%s)", intakeOut,
                    intakeOut > 0 ? "IN" : intakeOut < 0 ? "OUT" : "stopped");
            telemetry.addData("Current L/R (A)", "%.2f | %.2f",
                    robot.intakeLeft.getCurrent(CurrentUnit.AMPS),
                    robot.intakeRight.getCurrent(CurrentUnit.AMPS));

            telemetry.addLine();
            telemetry.addLine("=== Catapult ===");
            telemetry.addData("Hold", holding ? "ON (press A to release)" : releasing ? "RELEASING" : "off");
            telemetry.addData("Power", "%.2f  (%s)", catapultOut,
                    releasing && catapultOut < 0 ? "RELEASING" : catapultOut < 0 ? "UP"
                            : gamepad1.right_bumper ? "DOWN" : holding ? "HOLDING" : "stopped");
            telemetry.addData("Encoder L/R", "%d | %d",
                    robot.catapultLeft.getCurrentPosition(),
                    robot.catapultRight.getCurrentPosition());
            telemetry.addData("Current L/R (A)", "%.2f | %.2f",
                    robot.catapultLeft.getCurrent(CurrentUnit.AMPS),
                    robot.catapultRight.getCurrent(CurrentUnit.AMPS));
            telemetry.update();
        }

        robot.drive(0, 0, 0);
        robot.stopMechanisms();
    }

    private static double clipPower(double power) {
        // round to avoid 0.30000000004-style drift from repeated +/- STEP
        return Range.clip(Math.round(power * 100) / 100.0, 0, 1);
    }

    private static String mark(Setting current, Setting row) {
        return current == row ? ">> " : "   ";
    }
}
