package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.DriveBot;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

@TeleOp(name="Drive Pedro", group="Test")
public class DrivePedro extends LinearOpMode{
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose shootPose = p.of(57.49, 27.17, 90);
    private enum Mode{
        MANUAL,
        AUTOMATIC
    }
    private Mode currentMode = Mode.MANUAL;

    @Override
    public void runOpMode() {

        follower = Constants.create(hardwareMap);

        DriveBot robot = new DriveBot(this);

        telemetry.addLine("waiting for start");
        telemetry.update();

        waitForStart();

        //start from saved auto pose
        follower.setPose(Constants.savedPose);

        while (opModeIsActive()) {
            follower.update();
            com.pedropathing.ivy.Scheduler.execute();
            Pose robotPose = follower.pose();

            switch(currentMode){
                case MANUAL:
                    DrivePowers powers = ManualDrive.fieldCentric(
                            -gamepad1.left_stick_y,
                            gamepad1.left_stick_x,
                            gamepad1.right_stick_x,
                            follower.pose().heading()
                    );
                    follower.manual(powers);

                    if(gamepad1.a){
                        schedule(follow(follower, line(robotPose, shootPose).linear(robotPose, shootPose)));
                        currentMode = Mode.AUTOMATIC;
                    }
                    break;
                case AUTOMATIC:
                    if(Math.abs(gamepad1.left_stick_y)>0.1 || Math.abs(gamepad1.left_stick_x)>0.1 || Math.abs(gamepad1.right_stick_x)>0.1){
                        com.pedropathing.ivy.Scheduler.reset();
                        currentMode = Mode.MANUAL;
                    }

                    if(!follower.mode().equals("FOLLOW")){
                        currentMode = Mode.MANUAL;
                    }
                    break;
            }

            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        }
    }
}
