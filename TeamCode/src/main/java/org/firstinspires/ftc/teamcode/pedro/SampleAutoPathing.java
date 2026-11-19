package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;

import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name="SampleAutoPathing")
public class SampleAutoPathing extends OpMode {

    private Follower follower;

    private DcMotor catapultMotorLeft, catapultMotorRight;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(56, 8, 90);
    private final Pose shootPose = p.of(56.85, 28.99, 90);
    private final Pose shootIntake = p.of(12.13, 15.26, 270);
    private final Pose shootPose2 = p.of(29.1, 84.87, 77);
    private final Pose shootPose2Cont = p.of(57.94, 111.81, 270);
    private final Pose shootPose3 = p.of(47.06, 130, 90);
    private final Pose shoot3 = p.of(57.9, 111.83, 270);

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        catapultMotorLeft = hardwareMap.get(DcMotor.class, "catapultMotorLeft");
        catapultMotorRight = hardwareMap.get(DcMotor.class, "catapultMotorRight");

        //test these
        catapultMotorLeft.setDirection(DcMotor.Direction.REVERSE);
        catapultMotorRight.setDirection(DcMotor.Direction.FORWARD);

        catapultMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        catapultMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private Path startToScore(){
        return line(startPose, shootPose).linear(startPose, shootPose);
    }
    private Path scoreToIntake(){
        return line(shootPose, shootIntake).linear(shootPose, shootIntake);
    }
    private Path secondShoot(){
        return line(shootIntake, shootPose2).linear(shootIntake, shootPose2);
    }
    private Path secondShootCont(){
        return line(shootPose2, shootPose2Cont).linear(shootPose2, shootPose2Cont);
    }
    private Path thirdShoot(){
        return line(shootPose2Cont, shootPose3).linear(shootPose2Cont, shootPose3);
    }

    private Path thirdShootCont(){
        return line(shootPose3, shoot3).linear(shootPose3, shoot3);
    }

    public Command score(){
        /*return sequential(
                catapultMotorLeft.setPower(1.0),
                catapultMotorRight.setPower(1.0),
                waitMs(500),
                catapultMotorLeft.setPower(-1.0),
                catapultMotorRight.setPower(-1.0),
                waitMs(400),
                catapultMotorLeft.setPower(0.2),
                catapultMotorRight.setPower(0.2));
         */

        return null; //placeholder bc idk how to do ts the code above won't work
        //i think you need smth with like lambda expressions, but idk how to do that
    }

    @Override
    public void start(){
        schedule(sequential(
                follow(follower, startToScore()),
                score(),
                follow(follower, scoreToIntake()),
                follow(follower, secondShoot()),
                follow(follower, secondShootCont()),
                score(),
                follow(follower, thirdShoot()),
                follow(follower, thirdShootCont()),
                score()
        ));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    //save ending pose for teleop
    @Override
    public void stop(){
        Constants.savedPose = follower.pose();
    }
}
