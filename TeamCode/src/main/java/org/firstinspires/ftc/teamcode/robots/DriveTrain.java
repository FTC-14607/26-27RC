package org.firstinspires.ftc.teamcode.robots;

/** Anything that can drive the robot robot-centric (MecanumDrive). Pedro's follower is used instead in competition code. */
public interface DriveTrain {

    double[] drive(double throttle, double strafe, double rotate);
    void brake();
}