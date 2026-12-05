package org.firstinspires.ftc.teamcode.teleops.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Spins one motor (or a group of motors) at a time so you can check which way each one turns,
 * and flip directions live until everything is right. Telemetry prints the direction of every
 * motor so you can copy the final values into the robot code.
 *
 * Controls (gamepad1):
 *   D-pad up / down     select motor or group
 *   D-pad left / right  test power -/+ 0.1
 *   A (hold)            run selected at +test power
 *   B (hold)            run selected at -test power
 *   Left stick Y        run selected proportionally (up = +)
 *   X                   flip direction of the selected motor(s)
 *   Y                   reset encoders
 *
 * Positive power should make:
 *   drive motors      -> robot move forward
 *   intake motors     -> pull game pieces in
 *   catapult motors   -> move the catapult down into the loading position
 */
@TeleOp(name = "Motor Direction Test", group = "Test")
public class MotorDirectionTest extends LinearOpMode {

    private static final double DEFAULT_POWER = 0.3;
    private static final double STICK_DEADBAND = 0.05;

    // name, hub label, starting direction (verified directions, same as CheckmateBot)
    private static final String[] NAMES = {
            "frontLeft", "frontRight", "backLeft", "backRight",
            "intakeLeft", "intakeRight",
            "catapultLeft", "catapultRight"
    };
    private static final String[] PORTS = {
            "CH 2", "EH 2", "CH 3", "EH 3",
            "CH 0", "EH 0",
            "CH 1", "EH 1"
    };
    private static final DcMotorSimple.Direction[] START_DIRECTIONS = {
            DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE,
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE
    };

    // selectable entries: each is a label + the motor indices it controls
    private static final String[] SELECTION_LABELS = {
            "frontLeft", "frontRight", "backLeft", "backRight",
            "ALL DRIVE (should drive straight forward)",
            "intakeLeft", "intakeRight", "BOTH INTAKE",
            "catapultLeft", "catapultRight", "BOTH CATAPULT"
    };
    private static final int[][] SELECTION_MOTORS = {
            {0}, {1}, {2}, {3},
            {0, 1, 2, 3},
            {4}, {5}, {4, 5},
            {6}, {7}, {6, 7}
    };

    private final DcMotorEx[] motors = new DcMotorEx[NAMES.length];

    @Override
    public void runOpMode() {
        for (int i = 0; i < NAMES.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, NAMES[i]);
            motors[i].setDirection(START_DIRECTIONS[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Motor Direction Test ready.");
        telemetry.addLine("Put the robot on a stand / wheels off the ground!");
        telemetry.addLine("Catapult: start with low power, it may have limited travel.");
        telemetry.update();

        waitForStart();

        int selected = 0;
        double testPower = DEFAULT_POWER;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
        boolean prevX = false, prevY = false;

        while (opModeIsActive()) {
            // ---------- Edge-triggered buttons ----------
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean x = gamepad1.x, y = gamepad1.y;

            if (up && !prevUp || down && !prevDown) {
                stopAll(); // don't leave the previous selection spinning
                int step = (up && !prevUp) ? -1 : 1;
                selected = (selected + step + SELECTION_LABELS.length) % SELECTION_LABELS.length;
            }
            if (left && !prevLeft) testPower = Range.clip(testPower - 0.1, 0.1, 1.0);
            if (right && !prevRight) testPower = Range.clip(testPower + 0.1, 0.1, 1.0);
            if (x && !prevX) {
                for (int i : SELECTION_MOTORS[selected]) {
                    motors[i].setDirection(motors[i].getDirection() == DcMotorSimple.Direction.FORWARD
                            ? DcMotorSimple.Direction.REVERSE
                            : DcMotorSimple.Direction.FORWARD);
                }
            }
            if (y && !prevY) {
                for (DcMotorEx m : motors) {
                    m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }

            prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
            prevX = x; prevY = y;

            // ---------- Power ----------
            double power = 0;
            double stick = -gamepad1.left_stick_y; // stick up is negative
            if (gamepad1.a) power = testPower;
            else if (gamepad1.b) power = -testPower;
            else if (Math.abs(stick) > STICK_DEADBAND) power = stick * testPower;

            for (int i : SELECTION_MOTORS[selected]) motors[i].setPower(power);

            // ---------- Telemetry ----------
            telemetry.addData("Selected", SELECTION_LABELS[selected]);
            telemetry.addData("Test power", "%.1f", testPower);
            telemetry.addData("Applied power", "%.2f", power);
            telemetry.addLine();
            telemetry.addLine("name (port): direction | encoder | amps");
            for (int i = 0; i < NAMES.length; i++) {
                boolean active = contains(SELECTION_MOTORS[selected], i);
                telemetry.addLine(String.format("%s%s (%s): %s | %d | %.2f",
                        active ? ">> " : "   ",
                        NAMES[i], PORTS[i],
                        motors[i].getDirection(),
                        motors[i].getCurrentPosition(),
                        motors[i].getCurrent(CurrentUnit.AMPS)));
            }
            telemetry.addLine();
            telemetry.addLine("Dpad U/D select | Dpad L/R power | A/B or stick run");
            telemetry.addLine("X flip direction | Y reset encoders");
            telemetry.update();
        }

        stopAll();
    }

    private void stopAll() {
        for (DcMotorEx m : motors) m.setPower(0);
    }

    private static boolean contains(int[] arr, int value) {
        for (int v : arr) if (v == value) return true;
        return false;
    }
}
