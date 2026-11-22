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

//    private DcMotor catapultMotorLeft, catapultMotorRight;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(56, 8, 90);
    private final Pose shootPose = p.of(56.85, 28.99, 90);
    private final Pose intake1 = p.of(12.13, 15.26, 270);
    private final Pose shoot2Mid = p.of(25.81, 94.73, 90);
    private final Pose shoot2 = p.of(57.26, 112.47, 270);
    private final Pose intakeF1Mid = p.of(25.2, 97.33, 270);
    private final Pose intakeF1 = p.of(15.63, 46.43, 180);
    private final Pose shoot3Mid = p.of(27.75, 93.34, 0);
    private final Pose shoot3 = p.of(57.79, 111.55, 270);
    private final Pose intakeF3 = p.of(46.52, 129.67, 90);
    private final Pose shoot4 = p.of(57.95, 114, 270);
    private final Pose park = p.of(7.17, 114.71, 180);

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

//        catapultMotorLeft = hardwareMap.get(DcMotor.class, "catapultMotorLeft");
//        catapultMotorRight = hardwareMap.get(DcMotor.class, "catapultMotorRight");
//
//        //test these
//        catapultMotorLeft.setDirection(DcMotor.Direction.REVERSE);
//        catapultMotorRight.setDirection(DcMotor.Direction.FORWARD);
//
//        catapultMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        catapultMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private Path startToScore(){
        return line(startPose, shootPose).linear(startPose, shootPose);
    }
    private Path scoreToIntakeFloor(){
        return line(shootPose, intake1).linear(shootPose, intake1);
    }
    private Path secondShootMid(){
        return line(intake1, shoot2Mid).linear(intake1, shoot2Mid);
    }
    private Path secondShoot(){
        return line(shoot2Mid, shoot2).linear(shoot2Mid, shoot2);
    }
    private Path intakeFlower1Mid(){
        return line(shoot2, intakeF1Mid).linear(shoot2, intakeF1Mid);
    }
    private Path intakeFlower1(){
        return line(intakeF1Mid, intakeF1).linear(intakeF1Mid, intakeF1);
    }
    private Path thirdShootMid(){
        return line(intakeF1, shoot3Mid).linear(intakeF1, shoot3Mid);
    }
    private Path thirdShoot(){
        return line(shoot3Mid, shoot3).linear(shoot3Mid, shoot3);
    }
    private Path intakeFlower3(){
        return line(shoot3, intakeF3).linear(shoot3, intakeF3);
    }
    private Path fourthShoot(){
        return line(intakeF3, shoot4).linear(intakeF3, shoot4);
    }
    private Path park(){
        return line(shoot4, park).linear(shoot4, park);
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

        return waitMs(2000); //placeholder bc idk how to do ts the code above won't work
        //i think you need smth with like lambda expressions, but idk how to do that
    }

    public Command intake(){
        return waitMs(3000);
    }

    @Override
    public void start(){
        schedule(sequential(
                follow(follower, startToScore()),
                score(),
                follow(follower, scoreToIntakeFloor()),
                intake(),
                follow(follower, secondShootMid()),
                follow(follower, secondShoot()),
                score(),
                follow(follower, intakeFlower1Mid()),
                follow(follower, intakeFlower1()),
                intake(),
                follow(follower, thirdShootMid()),
                follow(follower, thirdShoot()),
                score(),
                follow(follower, intakeFlower3()),
                intake(),
                follow(follower, fourthShoot()),
                score(),
                follow(follower, park())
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
