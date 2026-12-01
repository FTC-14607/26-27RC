package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robots.CompBot;

@TeleOp(name = "Test Final", group = "Competition")
public class TestFinal extends LinearOpMode {

    private static final double STEP = 0.05;
    private static final double TRIGGER_DEADBAND = 0.05;

    private enum Setting{
        DRIVE,
        INTAKE,
        INTAKE_PULSE,
        CATAPULT,
        HOLD,
        RELEASE_POWER,
        RELEASE_TIME
    }

    @Override
    public void runOpMode() {
        CompBot robot = new CompBot(this);
        robot.showTelemetry = false;

        double intakePower = 0.70;
        double intakePulseTime = 0.30;
        double catapultPower = 0.90;
        double holdPower = 0.90;
        double releasePower = 0.90;
        double releaseTime = 0.25;

        boolean holding = false;
        boolean releasing = false;
        boolean pulsingIntake = false;

        ElapsedTime releaseTimer = new ElapsedTime();
        ElapsedTime intakePulseTimer = new ElapsedTime();
        Setting setting = Setting.DRIVE;

        telemetry.addLine("robot initialized...waiting for start");
        telemetry.update();

        waitForStart();

        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLeft = false;
        boolean prevRight = false;
        boolean prevBack = false;
        boolean prevA = false;
        boolean prevRightTriggerActive = false;

        while(opModeIsActive()){
            robot.update();
            //power adjustments
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean back = gamepad1.back;
            boolean a = gamepad1.a;

            Setting[] settings = Setting.values();

            if(right && !prevRight){
                setting = settings[(setting.ordinal()+1)%settings.length];
            }
            if(left && !prevLeft){
                setting = settings[(setting.ordinal()+settings.length-1)%settings.length];
            }

            double delta = 0;
            if(up && !prevUp){
                delta = STEP;
            }else if(down && !prevDown){
                delta = -STEP;
            }

            if(delta != 0){
                switch (setting){
                    case DRIVE:
                        robot.maxDrivePower = clipPower(robot.maxDrivePower+delta);
                        break;
                    case INTAKE:
                        intakePower = clipPower(intakePower+delta);
                        break;
                    case INTAKE_PULSE:
                        intakePulseTime = clipPower(intakePulseTime+delta);
                        break;
                    case CATAPULT:
                        catapultPower = clipPower(catapultPower+delta);
                        break;
                    case HOLD:
                        holdPower = clipPower(holdPower+delta);
                        break;
                    case RELEASE_POWER:
                        releasePower = clipPower(releasePower+delta);
                        break;
                    case RELEASE_TIME:
                        releaseTime = clipPower(releaseTime+delta);
                        break;
                }
            }

            if(back && !prevBack){
                robot.resetCatapultEncoders();
            }

            if(a && !prevA){
                if(holding){
                    holding = false;
                    releasing = true;
                    releaseTimer.reset();
                }else{
                    holding = true;
                    releasing = false;
                }
            }

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;
            prevBack = back;
            prevA = a;

            //drive
            double throttle = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;
            robot.drive(throttle, strafe, rotate);

            //intake
            boolean rightTriggerActive = gamepad1.right_trigger>TRIGGER_DEADBAND;
            boolean leftTriggerActive = gamepad1.left_trigger>TRIGGER_DEADBAND;

            if(rightTriggerActive && !prevRightTriggerActive && intakePulseTime > 0){
                pulsingIntake = true;
                intakePulseTimer.reset();
            }

            if(!rightTriggerActive || intakePulseTimer.seconds() >= intakePulseTime){
                pulsingIntake = false;
            }
            prevRightTriggerActive = rightTriggerActive;

            double intakeOut = 0;
            if(leftTriggerActive){
                intakeOut = -gamepad1.left_trigger * intakePower;
            }else if(rightTriggerActive){
                if (pulsingIntake) {
                    intakeOut = -intakePower; //kick out to unjam
                }else{
                    intakeOut = gamepad1.right_trigger * intakePower; //normal intake
                }
            }
            robot.setIntakePower(intakeOut);

            //catapult
            if(gamepad1.left_bumper){
                holding = false;
            }
            if(gamepad1.left_bumper || gamepad1.right_bumper){
                releasing = false;
            }
            if(releasing && releaseTimer.seconds() >= releaseTime){
                releasing = false;
            }

            double catapultOut = 0;
            if(gamepad1.right_bumper){
                catapultOut = catapultPower;
            }else if(gamepad1.left_bumper){
                catapultOut = -catapultPower;
            }else if(releasing){
                catapultOut = -releasePower;
            }else if(holding){
                catapultOut = holdPower;
            }
            robot.setCatapultPower(catapultOut);

            String intakeState = "stopped";
            if(pulsingIntake){
                intakeState = "PULSE OUT";
            }else if(intakeOut > 0){
                intakeState = "IN";
            }else if(intakeOut < 0){
                intakeState = "OUT";
            }

            String catapultState = "stopped";
            if(releasing && catapultOut < 0){
                catapultState = "RELEASING";
            }else if(catapultOut < 0){
                catapultState = "UP";
            }else if(gamepad1.right_bumper){
                catapultState = "DOWN";
            }else if(holding){
                catapultState = "HOLDING";
            }

            telemetry.addLine("=== Power Settings (dpad L/R select, U/D edit) ===");
            telemetry.addLine(mark(setting, Setting.DRIVE) + String.format("Drive max:    %.2f", robot.maxDrivePower));
            telemetry.addLine(mark(setting, Setting.INTAKE) + String.format("Intake:       %.2f", intakePower));
            telemetry.addLine(mark(setting, Setting.INTAKE_PULSE) + String.format("Intake pulse: %.2fs", intakePulseTime));
            telemetry.addLine(mark(setting, Setting.CATAPULT) + String.format("Catapult:     %.2f", catapultPower));
            telemetry.addLine(mark(setting, Setting.HOLD) + String.format("Hold:         %.2f", holdPower));
            telemetry.addLine(mark(setting, Setting.RELEASE_POWER) + String.format("Release:      %.2f", releasePower));
            telemetry.addLine(mark(setting, Setting.RELEASE_TIME) + String.format("Release t:    %.2fs", releaseTime));

            telemetry.addLine();
            telemetry.addLine("=== Drive ===");
            telemetry.addData("Inputs (t,s,r)", "%5.2f | %5.2f | %5.2f", throttle, strafe, rotate);
            telemetry.addData("Voltage", "%.2fV", robot.controlHubVoltage);
            telemetry.addData("Heading", "%.1f°", robot.orientation.getYaw());

            telemetry.addLine();
            telemetry.addLine("=== Intake ===");
            telemetry.addData("Power", "%.2f  (%s)", intakeOut, intakeState);
            telemetry.addData("Current L/R (A)", "%.2f | %.2f",
                    robot.intakeLeft.getCurrent(CurrentUnit.AMPS),
                    robot.intakeRight.getCurrent(CurrentUnit.AMPS));

            telemetry.addLine();
            telemetry.addLine("=== Catapult ===");
            telemetry.addData("Hold", holding ? "ON (press A to release)" : releasing ? "RELEASING" : "off");
            telemetry.addData("Power", "%.2f  (%s)", catapultOut, catapultState);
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

    private static double clipPower(double power){
        return Range.clip(Math.round(power*100)/100.0, 0, 1);
    }

    private static String mark(Setting current, Setting row){
        if(current == row){
            return ">> ";
        }else{
            return "   ";
        }
    }
}