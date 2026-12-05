package org.firstinspires.ftc.teamcode.robots;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanisms.Catapult;

/**
 * CHECKMATE, team 14607's 2026-27 (BIOBUZZ) robot: the DriveBot drivetrain plus the intake and catapult.
 * Same pattern as last year's BoBot: one class that owns every motor, made once per OpMode.
 *
 * Directions (verified with Motor Direction Test):
 *   intake   + power -> spins inward (pulls balls in)
 *   catapult + power -> moves down into the loading position
 */
public class CheckmateBot extends DriveBot {

    public DcMotorEx intakeLeft, intakeRight;
    public DcMotorEx catapultLeft, catapultRight;
    public DcMotorEx[] intake, catapultMotors;
    /**
     * The catapult mechanism (mechanisms/Catapult.java). Every competition OpMode uses this one object.
     * It only moves the motors when an OpMode calls robot.catapult.update() each loop, so test OpModes
     * that call setCatapultPower() directly (RobotTest) still work.
     */
    public Catapult catapult;

    public CheckmateBot(LinearOpMode opmode) {
        super(opmode);

        intakeLeft    = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight   = hardwareMap.get(DcMotorEx.class, "intakeRight");
        catapultLeft  = hardwareMap.get(DcMotorEx.class, "catapultLeft");
        catapultRight = hardwareMap.get(DcMotorEx.class, "catapultRight");
        intake   = new DcMotorEx[]{intakeLeft, intakeRight};
        catapultMotors = new DcMotorEx[]{catapultLeft, catapultRight};

        intakeLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeRight.setDirection(DcMotorSimple.Direction.REVERSE);
        catapultLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        catapultRight.setDirection(DcMotorSimple.Direction.REVERSE);

        setZeroPowerBehavior(intake, DcMotor.ZeroPowerBehavior.FLOAT);
        setZeroPowerBehavior(catapultMotors, DcMotor.ZeroPowerBehavior.BRAKE);

        // run mode can be left over from the previous OpMode, so always start from a known one
        resetCatapultEncoders();
        setRunMode(intake, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        catapult = new Catapult(this);
    }

    /** @param power + pulls balls in, - spits them out */
    public void setIntakePower(double power) {
        for (DcMotorEx motor : intake) motor.setPower(power);
    }

    /** @param power + moves the catapult down to load, - moves it back up */
    public void setCatapultPower(double power) {
        for (DcMotorEx motor : catapultMotors) motor.setPower(power);
    }

    public void resetCatapultEncoders() {
        setRunMode(catapultMotors, DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setRunMode(catapultMotors, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void stopMechanisms() {
        setIntakePower(0);
        setCatapultPower(0);
    }
}
