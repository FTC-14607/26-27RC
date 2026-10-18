package org.firstinspires.ftc.teamcode.robots;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Robot with nothing but four mecanum wheels, and (optional) built-in encoders.
 */
public abstract class MecanumDrive extends RobotBase implements DriveTrain {

    public DcMotorEx frontRight, frontLeft, backRight, backLeft;
    public DcMotorEx[] drivetrain;
    public double maxDrivePower = 0.85; //we can change this if needed this is the max drive power

    // physical constants
    public double WHEEL_DIAMETER; // inches
    public double WHEEL_CIRCUMFERENCE; // inches
    public double DRIVETRAIN_TICKS; // ticks
    public double STRAFE_MULTIPLIER = 1.;
    public double STRAIGHT_ROTATION_CORRECTION = 0;
    public double STRAFE_ROTATION_CORRECTION = 0;

    public MecanumDrive(LinearOpMode opModeInstance) {
        super(opModeInstance);
    //here we see mapping to different parts of the robot
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        drivetrain = new DcMotorEx[]{frontRight, frontLeft, backRight, backLeft};

        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
        backLeft.setDirection(DcMotorEx.Direction.REVERSE);
        for (DcMotorEx motor : drivetrain) {
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }
        // run mode can be left over from the previous OpMode, so always start from a known one
        resetDriveTrainEncoders();
    }

    // ------------------------------------- MISC METHODS ------------------------------------------
    /**
     * Assigns the current position of every motor on the drivetrain to tick (position) 0
     */
    public void resetDriveTrainEncoders() {
        setRunMode(drivetrain, DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // STOP_AND_RESET_ENCODER ignores setPower, so turn the motors back on (encoders still count)
        setRunMode(drivetrain, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Converts a distance on the field to a number of ticks for the motor to rotate about
     * @param distance (inches)
     * @return Ticks for the drivetrain motors to turn
     */
    public int distanceToTicks(double distance) { return distanceToTicks(distance, false); }

    public int distanceToTicks(double distance, boolean strafe) {
        return (int) Math.round( (distance/WHEEL_CIRCUMFERENCE * DRIVETRAIN_TICKS) * (strafe ? 1.2:1)  );
    }

    // --------------------------------- MOVEMENT METHODS ------------------------------------------
    /**
     * Sets all motor powers. (voltage-based, not encoder-based)
     * @param throttle [-1, 1] power with which to straight forward and back
     * @param strafe   [-1, 1] power with which to strafe right and left
     * @param rotate   [-1, 1] power with which to rotate clockwise and counterclockwise
     * @return powers motors have been set to
     */
    public double[] drive(double throttle, double strafe, double rotate) {
        strafe *= STRAFE_MULTIPLIER;

        // TODO: setup corrections
        rotate += throttle * STRAIGHT_ROTATION_CORRECTION + strafe * STRAFE_ROTATION_CORRECTION;

        double fRPower = throttle - strafe - rotate;
        double fLPower = throttle + strafe + rotate;
        double bRPower = throttle + strafe - rotate;
        double bLPower = throttle - strafe + rotate;

        double[] powers = { fRPower, fLPower, bRPower, bLPower };

        // normalize to [-1, 1] keeping wheel ratios (gm0), then scale so full stick = maxDrivePower
        // TODO: maybe also use motor.isMotorOverCurrent(); (test if it affects loop speed)

        double maxInput = Math.abs(throttle) + Math.abs(strafe) + Math.abs(rotate);
        double denominator = Math.max(maxInput, 1);

        for (int i = 0; i < 4; i++)
            powers[i] = scalePower(powers[i] / denominator * maxDrivePower);

        // on a low battery voltage scaling can push past 1; shrink all wheels together to keep ratios
        double maxPower = 1;
        for (double power : powers)
            maxPower = Math.max(maxPower, Math.abs(power));

        for (int i = 0; i < 4; i++) {
            powers[i] /= maxPower;
            drivetrain[i].setPower(powers[i]);
        }

        // telemetry
        if (showTelemetry) {
            telemetry.addData("Drive Inputs (t,s,r)",
                    "%5.2f | %5.2f | %5.2f", throttle, strafe, rotate);
            telemetry.addData("Normalizing Inputs", maxInput > 1);
            telemetry.addData("Voltage (scaler)", "%5.2fV (%4.2f)", controlHubVoltage, voltageScaler);
            telemetry.addData("Drive Powers (fr,fl,br,bl)",
                    "%5.2f | %5.2f | %5.2f | %5.2f", powers[0], powers[1], powers[2], powers[3]);
        }

        return powers;
    }

    public void brake() {
        setZeroPowerBehavior(drivetrain, DcMotor.ZeroPowerBehavior.BRAKE);
        drive(0,0,0);
    }

}
