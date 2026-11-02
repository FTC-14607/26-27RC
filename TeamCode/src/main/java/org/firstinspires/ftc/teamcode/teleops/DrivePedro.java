package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

@TeleOp(name="Drive Pedro", group="Test")
public class DrivePedro extends LinearOpMode{
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose shootPose = p.of(56, 28.44, 180);
    private enum Mode{
        MANUAL,
        AUTOMATIC
    }
    private Mode currentMode = Mode.MANUAL;

    @Override
    public void runOpMode() {

        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        telemetry.addLine("waiting for start");
        telemetry.update();

        waitForStart();

        //start from saved auto pose
        follower.setPose(Constants.savedPose);

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            Pose robotPose = follower.pose();

            boolean goToShoot = gamepad1.left_trigger > 0.5;

            switch(currentMode){
                case MANUAL:
                    DrivePowers powers = ManualDrive.fieldCentric(
                            -gamepad1.left_stick_y,
                            gamepad1.left_stick_x,
                            gamepad1.right_stick_x,
                            robotPose.heading()
                    );
                    follower.manual(powers);

                    if(goToShoot){
                        schedule(follow(follower, line(robotPose, shootPose).linear(robotPose, shootPose)));
                        currentMode = Mode.AUTOMATIC;
                    }
                    break;
                case AUTOMATIC:
                    if(!goToShoot){
                        Scheduler.reset();
                        currentMode = Mode.MANUAL;
                    }
                    break;
            }

            telemetry.addData("Mode", currentMode);
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.update();
        }
    }
}
