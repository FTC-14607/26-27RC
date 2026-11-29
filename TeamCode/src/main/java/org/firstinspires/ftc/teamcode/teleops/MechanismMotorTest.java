package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name="Mechanism Motor Test", group="Test")
public class MechanismMotorTest extends LinearOpMode {

    private static final double MAX_POWER = 1;

    @Override
    public void runOpMode() {

        DcMotorEx leftMotor = initMotor("backLeft");
        DcMotorEx rightMotor = initMotor("backRight");

        telemetry.addLine("Mechanism Motor Test ready.");
        telemetry.addLine("Left stick Y -> 'backLeft', right stick Y -> 'backRight'.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Stick up = negative Y, so flip it: up -> +0.8, down -> -0.8
            double leftPower = -gamepad1.left_stick_y * MAX_POWER;
            double rightPower = gamepad1.right_stick_y * MAX_POWER;
            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            addMotorTelemetry("backLeft", leftMotor, leftPower);
            addMotorTelemetry("backRight", rightMotor, rightPower);
            telemetry.update();
        }

        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }

    private DcMotorEx initMotor(String name) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    private void addMotorTelemetry(String name, DcMotorEx motor, double power) {
        telemetry.addLine("=== " + name + " ===");
        telemetry.addData("Power", "%.2f", power);
        telemetry.addData("Encoder", motor.getCurrentPosition());
        telemetry.addData("Current (A)", "%.2f", motor.getCurrent(CurrentUnit.AMPS));
    }
}
