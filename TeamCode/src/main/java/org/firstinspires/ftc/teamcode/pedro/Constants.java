package org.firstinspires.ftc.teamcode.pedro;

/*
 * Pedro Pathing setup for THIS robot: drivetrain motor names/directions, Pinpoint odometry offsets,
 * Foresight follower gains and speed/accel limits, and the pose handed from auto to teleop.
 * Numbers here come from the Pedro tuners (pedro/Tuning.java). Re-run them after any drivetrain change.
 */

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    //save ending pose for teleop
    public static com.pedropathing.math.Pose savedPose = new com.pedropathing.math.Pose(56, 28.44, Math.toRadians(180));
    // ADDED (Dec 4 2026, Claude)
    //   was: (nothing) teleop always trusted savedPose, even when no auto ran before it, so it used
    //        the made-up default above (x56 y28.44 facing 180) and field-centric drive pointed the wrong way.
    //   now: autos that save their end pose also set this to true; MainTeleOp only uses savedPose when
    //        it's true and otherwise starts from the auto start pose and tells the drivers.
    //   why: plan item 15 (safe default pose). Every auto (AllianceAutoBase) sets it false at its init and true once running.
    //        (after a
    //        robot restart it is false). For a trusted pose, run one of the 4 autos before Main TeleOp.
    public static boolean savedPoseFromAuto = false;
    // ADDED Dec 5 2026 (Claude): which alliance the last auto ran as, so Main TeleOp mirrors its
    // shooting/park spots and field-centric "forward" for blue without anyone touching a setting.
    public static boolean savedIsRed = true;
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.92335101750892);
        // The Pinpoint tuner gets the y pod's sign wrong on this robot (pushing left read -y), so the direction
        // AND the offset are flipped from its output. Flip BOTH or spins will drift. Re-check after every re-tune.
        c.yPodOffset.set(-5.587472390002152);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3234195883654506);
                Controller secondaryTranslationalForward = Controller.proportional(0.11949489597047214);
                Controller primaryTranslationalLateral = Controller.proportional(0.5904306116152354);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21814833439532538);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018076946726892945));
                c.brake.set(Controller.proportionalFeedforward(0.015365404717859002));

                c.headingFeedback.set(Controller.proportional(5.475720383271273));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.058889685221630544, 0.008320575672663734));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08505789232906999, 0.06873171689333636));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015870126077934263, 0.0012032235626847562));

                c.maxAchievableForwardVelocity.set(57.70511302736726);
                c.maxAchievableStrafeVelocity.set(42.88362459416888);
                c.naturalForwardDeceleration.set(34.9847186731897);
                c.naturalStrafeDeceleration.set(71.1610495526981);

                // maxAccelerationConstraint REMOVED: Foresight caps the target speed at (measured speed + accel * dt).
                // From a standstill that's ~1 in/s, the feedforward power is ~0.02, friction wins, and the robot never
                // starts moving (Line Test sat still). Don't add it back unless paths start from rest without it.
                c.maxDecelerationConstraint.set(60.0);
            }
    );


}