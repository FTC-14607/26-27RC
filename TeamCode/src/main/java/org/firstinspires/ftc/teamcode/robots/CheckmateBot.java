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

    // ---------- intake, with the catapult pause ----------
    /**
     * ADDED Dec 5 2026: the intake pauses while the catapult pulls big current (firing, returning,
     * homing). Why: two catapult motors near stall plus two intake motors plus the drive, all at once,
     * sag the battery the most. Pausing ~0.3 s means the shot gets the full battery voltage (more
     * consistent shots) and the hubs are far from a brownout. Set false to turn it off.
     */
    public static boolean PAUSE_INTAKE_WHILE_CATAPULT_BUSY = true;
    private double intakeRequest = 0;
    private boolean intakePaused = false;
    // ADDED Dec 6: never pause the intake longer than this in one go. Was: the pause lasted as long as the catapult
    // reported high current, so a catapult stuck mid-return kept the intake off forever and the robot just pushed the
    // GARDEN balls (one possible cause of the auto "stalling" at the GARDEN). A normal fire + return is ~0.3-0.5 s.
    public static double INTAKE_PAUSE_MAX_S = 0.8;
    private final com.qualcomm.robotcore.util.ElapsedTime pauseTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private boolean pauseWanted = false;

    /** @param power + pulls balls in, - spits them out. Held until changed; call updateIntake() each loop. */
    public void setIntakePower(double power) {
        intakeRequest = power;
        updateIntake();
    }

    /** Applies the requested intake power, or 0 while the catapult is busy. Call once per loop. */
    public void updateIntake() {
        boolean want = PAUSE_INTAKE_WHILE_CATAPULT_BUSY && intakeRequest != 0
                && catapult != null && catapult.isHighCurrent();
        if (want && !pauseWanted) pauseTimer.reset();   // a new pause starts now
        pauseWanted = want;
        intakePaused = want && pauseTimer.seconds() < INTAKE_PAUSE_MAX_S;   // CHANGED Dec 6: capped (see above)
        double power = intakePaused ? 0 : intakeRequest;
        for (DcMotorEx motor : intake) motor.setPower(power);
    }

    /** True while the intake is being held off for the catapult (for telemetry). */
    public boolean isIntakePaused() { return intakePaused; }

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
