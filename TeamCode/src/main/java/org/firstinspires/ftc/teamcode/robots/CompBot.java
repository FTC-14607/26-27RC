package org.firstinspires.ftc.teamcode.robots;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Full competition robot: the DriveBot drivetrain plus the intake and catapult.
 *
 * Directions (verified with Motor Direction Test):
 *   intake   + power -> spins inward (pulls balls in)
 *   catapult + power -> moves down into the loading position
 */
public class CompBot extends DriveBot {

    public DcMotorEx intakeLeft, intakeRight;
    public DcMotorEx catapultLeft, catapultRight;
    public DcMotorEx[] intake, catapult;

    public CompBot(LinearOpMode opmode) {
        super(opmode);

        intakeLeft    = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight   = hardwareMap.get(DcMotorEx.class, "intakeRight");
        catapultLeft  = hardwareMap.get(DcMotorEx.class, "catapultLeft");
        catapultRight = hardwareMap.get(DcMotorEx.class, "catapultRight");
        intake   = new DcMotorEx[]{intakeLeft, intakeRight};
        catapult = new DcMotorEx[]{catapultLeft, catapultRight};

        intakeLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeRight.setDirection(DcMotorSimple.Direction.REVERSE);
        catapultLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        catapultRight.setDirection(DcMotorSimple.Direction.REVERSE);

        setZeroPowerBehavior(intake, DcMotor.ZeroPowerBehavior.FLOAT);
        setZeroPowerBehavior(catapult, DcMotor.ZeroPowerBehavior.BRAKE);

        // run mode can be left over from the previous OpMode, so always start from a known one
        resetCatapultEncoders();
        setRunMode(intake, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** @param power + pulls balls in, - spits them out */
    public void setIntakePower(double power) {
        for (DcMotorEx motor : intake) motor.setPower(power);
    }

    /** @param power + moves the catapult down to load, - moves it back up */
    public void setCatapultPower(double power) {
        for (DcMotorEx motor : catapult) motor.setPower(power);
    }

    public void resetCatapultEncoders() {
        setRunMode(catapult, DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setRunMode(catapult, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void stopMechanisms() {
        setIntakePower(0);
        setCatapultPower(0);
    }
}
