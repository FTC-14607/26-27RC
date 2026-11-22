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
    private final Pose intakeF1 = p.of(12.13, 15.26, 270);
    private final Pose shootPose2 = p.of(56.72, 28.78, 90);
    private final Pose intakeF2 = p.of(12.9, 47.01, 180);
    private final Pose shootPose3mid = p.of(40.26, 110.88, 90);
    private final Pose shootPose3 = p.of(57.26, 112.47, 270);
    private final Pose intakeF3 = p.of(47.13, 129.09, 90);
    private final Pose shootPose4 = p.of(57.33, 112.72, 270);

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
        return line(shootPose, intakeF1).linear(shootPose, intakeF1);
    }
    private Path secondShoot(){
        return line(intakeF1, shootPose2).linear(intakeF1, shootPose2);
    }
    private Path secondShootCont(){
        return line(shootPose2, intakeF2).linear(shootPose2, intakeF2);
    }
    private Path thirdShoot(){
        return line(intakeF2, shootPose3mid).linear(intakeF2, shootPose3mid);
    }
    private Path thirdShootCont(){
        return line(shootPose3mid, shootPose3).linear(shootPose3mid, shootPose3);
    }
    private Path contShoot(){
        return line(shootPose3, intakeF3).linear(shootPose3, intakeF3);
    }
    private Path contShoot2(){
        return line(intakeF3, shootPose4).linear(intakeF3, shootPose4);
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
                //intake
                follow(follower, secondShoot()),
                score(),
                follow(follower, secondShootCont()),
                //intake
                follow(follower, thirdShoot()),
                follow(follower, thirdShootCont()),
                score(),
                follow(follower, contShoot()),
                //intake
                follow(follower, contShoot2()),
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
