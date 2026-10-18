package org.firstinspires.ftc.teamcode.robots;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;

/**
 * Drivetrain-only robot: four mecanum wheels + IMU, nothing else. Extend this (or MecanumDrive
 * directly) once this season's mechanisms are on the robot.
 */
public class DriveBot extends MecanumDrive {

    public DriveBot(LinearOpMode opmode) {
        super(opmode);

        // Robot geometry
        ROBOT_HEIGHT = 18;
        ROBOT_LENGTH = 18;
        ROBOT_WIDTH  = 18;

        // 96mm goBILDA mecanum wheels  -- we use the same each year
        WHEEL_DIAMETER      = 9.6 / 2.54;
        WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * Math.PI;
        DRIVETRAIN_TICKS    = 537.68984;

        // Tuning for strafing
        STRAFE_MULTIPLIER            = 1.3;
        STRAIGHT_ROTATION_CORRECTION = 0;
        STRAFE_ROTATION_CORRECTION   = 0;

        // Control Hub mounting: logo up, USB ports facing right
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT)));
        imu.resetYaw();
        updateOrientation();
    }

    public void update() {
        updateVoltage();
        updateOrientation();
    }

    public void updateOrientation() {
        orientation = imu.getRobotYawPitchRollAngles();
    }
}
