package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.CompBot;

@Autonomous(name = "Red Up Auto", group = "Autonomous")
public class RedUpAuto extends LinearOpMode {

    private Follower follower;
    private CompBot robot;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 9.0623, 90);
    private final Pose path1 = poseFactory.of(56.8498, 28.9887, 90);
    private final Pose point2Start = poseFactory.of(56.8498, 28.9887, 90);
    private final Pose point2 = poseFactory.of(11.2818, 11.0146, 270);
    private final Pose point3Start = poseFactory.of(11.2818, 11.0146, 270);
    private final Pose point3 = poseFactory.of(25.6398, 96.8752, 90);
    private final Pose point4Start = poseFactory.of(25.6398, 96.8752, 90);
    private final Pose point4 = poseFactory.of(57.2592, 112.4669, 270);
    private final Pose point5Start = poseFactory.of(57.2592, 112.4669, 270);
    private final Pose point5 = poseFactory.of(25.199, 97.332, 270);
    private final Pose point6Start = poseFactory.of(25.199, 97.332, 270);
    private final Pose point6 = poseFactory.of(12.2347, 48.3443, 180);
    private final Pose point7Start = poseFactory.of(12.2347, 48.3443, 190);
    private final Pose point7 = poseFactory.of(27.7459, 93.3375, 0);
    private final Pose point8Start = poseFactory.of(27.7459, 93.3375, 0);
    private final Pose point8 = poseFactory.of(57.7923, 111.5474, 270);
    private final Pose point9Start = poseFactory.of(57.7923, 111.5474, 270);
    private final Pose point9 = poseFactory.of(45.6679, 129.8833, 90);
    private final Pose point10Start = poseFactory.of(45.6679, 129.8833, 90);
    private final Pose point10 = poseFactory.of(58.5902, 112.089, 270);
    private final Pose point11Start = poseFactory.of(58.5902, 112.089, 270);
    private final Pose point11 = poseFactory.of(10.5668, 115.9821, 180);

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                score(),
                follow(follower, path2()),
                intake(),
                follow(follower, path3()),
                follow(follower, path4()),
                score(),
                follow(follower, path5()),
                follow(follower, path6()),
                intake(),
                follow(follower, path7()),
                follow(follower, path8()),
                score(),
                follow(follower, path9()),
                intake(),
                follow(follower, path10()),
                score(),
                follow(follower, path11())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        robot = new CompBot(this);

        follower.setPose(start);
        follower.update();

        waitForStart();

        instant(() -> robot.setCatapultPower(0.8));
        schedule(autoRoutine());

        while(opModeIsActive()){
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if(follower.currentPath() != null){
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11);
    }

    public Command score(){
        return sequential(
                instant(() -> robot.setCatapultPower(-0.9)),
                waitMs(250),
                instant(() -> robot.setCatapultPower(0))
        );
    }

    public Command intake(){
        return sequential(
                instant(() -> robot.setCatapultPower(0.9)),
                waitMs(250),
                instant(() -> robot.setCatapultPower(0.8)),
                instant(() -> robot.setIntakePower(0.6)),
                waitMs(1500),
                instant(() -> robot.setIntakePower(0))
        );
    }
}