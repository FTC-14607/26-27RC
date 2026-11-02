package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name="SampleAutoPathing")
public class SampleAutoPathing extends OpMode {

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(56, 8, 90);
    private final Pose shootPose = p.of(56, 28.441838649155716, 180);
    private final Pose spinStartPose = p.of(56, 8, 90);
    private final Pose spinMidPose = p.of(56, 8, 270);
    private final Pose spinEndPose = p.of(56, 8, 90);

    private Path startToScore(){
        return line(startPose, shootPose).linear(startPose, shootPose);
    }

    private Path spin(){
        return path(
                line(spinStartPose, spinMidPose).linear(spinStartPose, spinMidPose),
                line(spinMidPose, spinEndPose).linear(spinMidPose, spinEndPose));
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(spinStartPose);
        follower.update();
    }

    @Override
    public void start(){
        schedule(follow(follower, startToScore()));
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
