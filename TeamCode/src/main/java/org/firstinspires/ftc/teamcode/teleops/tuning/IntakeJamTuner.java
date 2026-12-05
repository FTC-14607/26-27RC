package org.firstinspires.ftc.teamcode.teleops.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;
import org.firstinspires.ftc.teamcode.util.logging.CsvLogger;

/**
 * Finds the intake current that means "jammed", so jam detection can replace the outward pulse on
 * every trigger press. Logs intake current and speed while you feed balls and force jams.
 *
 * Controls (gamepad1):
 *   Right trigger    intake in (power set below)      Left trigger   intake out
 *   D-pad up/down    intake power +/- 0.05
 *   A (hold)         "this is a JAM right now"   (hold it for as long as it's jammed)
 *   B (hold)         "a ball is going through right now"
 *   (nothing held)   counts as running empty
 *
 * What to do: run empty for ~5 s, feed ~10 balls normally (hold B as each goes through), then
 * cause ~5 jams (hold A while jammed). The telemetry suggests a threshold, the CSV gives the
 * full picture.
 */
@TeleOp(name = "Tune: Intake Jam", group = "Tuning")
public class IntakeJamTuner extends LinearOpMode {

    public static double CURRENT_READ_INTERVAL = 0.02;   // seconds; current reads aren't bulk-cached
    private static final double TRIGGER_DEADBAND = 0.05;

    private CheckmateBot robot;
    private CsvLogger log;
    private double intakePower = 0.7;
    private double maxEmpty = 0, maxBall = 0, minJam = Double.MAX_VALUE, sumJam = 0;
    private int jamSamples = 0;
    private double currentLeft = 0, currentRight = 0;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private boolean wasRunning = false;
    private boolean prevUp, prevDown;

    @Override
    public void runOpMode() {
        robot = new CheckmateBot(this);
        robot.showTelemetry = false;
        log = new CsvLogger("intake_current",
                "time_s", "power", "label", "current_left_a", "current_right_a",
                "vel_left_tps", "vel_right_tps", "voltage");

        telemetry.addLine("Intake Jam Tuner ready.");
        telemetry.addData("Log", log.isOpen() ? log.getFileName() : "NOT OPEN (check SD)");
        telemetry.update();

        waitForStart();
        matchTimer.reset();

        while (opModeIsActive()) {
            robot.updateVoltage();
            controlIntake(gamepad1);

            boolean running = Math.abs(robot.intakeLeft.getPower()) > 0.01;
            if (running && !wasRunning) spinUpTimer.reset();
            wasRunning = running;

            if (running && currentTimer.seconds() >= CURRENT_READ_INTERVAL) {
                currentTimer.reset();
                currentLeft = robot.intakeLeft.getCurrent(CurrentUnit.AMPS);
                currentRight = robot.intakeRight.getCurrent(CurrentUnit.AMPS);
                double current = Math.max(currentLeft, currentRight);

                // label the start-up spike and outward running separately so they don't skew the threshold
                String label;
                if (robot.intakeLeft.getPower() < 0) label = "out";
                else if (spinUpTimer.seconds() <= 0.3) label = "spinup";
                else label = gamepad1.a ? "jam" : gamepad1.b ? "ball" : "empty";
                if (!label.equals("out") && !label.equals("spinup")) {
                    if (label.equals("jam")) { minJam = Math.min(minJam, current); sumJam += current; jamSamples++; }
                    else if (label.equals("ball")) maxBall = Math.max(maxBall, current);
                    else maxEmpty = Math.max(maxEmpty, current);
                }
                log.log(matchTimer.seconds(), robot.intakeLeft.getPower(), label, currentLeft, currentRight,
                        robot.intakeLeft.getVelocity(), robot.intakeRight.getVelocity(), robot.controlHubVoltage);
            }

            displayTelemetry();
        }

        robot.stopMechanisms();
        log.close();
    }

    private void controlIntake(Gamepad gamepad) {
        if (gamepad.dpad_up && !prevUp) intakePower = Math.round(Range.clip(intakePower + 0.05, 0.1, 1) * 100) / 100.0;
        if (gamepad.dpad_down && !prevDown) intakePower = Math.round(Range.clip(intakePower - 0.05, 0.1, 1) * 100) / 100.0;
        prevUp = gamepad.dpad_up; prevDown = gamepad.dpad_down;

        double input = gamepad.right_trigger - gamepad.left_trigger;
        robot.setIntakePower(Math.abs(input) > TRIGGER_DEADBAND ? Math.signum(input) * intakePower : 0);
    }

    private void displayTelemetry() {
        telemetry.addData("Intake power (dpad)", "%.2f", intakePower);
        telemetry.addData("Current L/R", "%.2f | %.2f A", currentLeft, currentRight);
        telemetry.addData("Label now", gamepad1.a ? "JAM" : gamepad1.b ? "BALL" : "empty");
        telemetry.addLine();
        telemetry.addData("Max current, empty", "%.2f A", maxEmpty);
        telemetry.addData("Max current, ball", "%.2f A", maxBall);
        if (jamSamples > 0) {
            telemetry.addData("Min / avg current, jam", "%.2f / %.2f A", minJam, sumJam / jamSamples);
            double normalMax = Math.max(maxEmpty, maxBall);
            if (minJam > normalMax)
                telemetry.addData("Suggested jam threshold", "%.2f A", (normalMax + minJam) / 2);
            else
                telemetry.addLine("Jam and normal currents overlap: use time-over-threshold or speed instead (see CSV)");
        }
        telemetry.addData("Log", "%s (%d rows)", log.getFileName(), log.getRowCount());
        telemetry.update();
    }
}
