package org.firstinspires.ftc.teamcode.pedro;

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
        c.xPodOffset.set(1.5851900896688147);
        // y pod was tuned with the wrong sign (Pose test read -y when pushed left), so both the
        // direction and the offset derived from it are flipped from the tuner's output
        c.yPodOffset.set(0.6688940994382844);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.18211345669191825);
                Controller secondaryTranslationalForward = Controller.proportional(0.06728605608647961);
                Controller primaryTranslationalLateral = Controller.proportional(0.23714076355343183);
                Controller secondaryTranslationalLateral = Controller.proportional(0.0876171756150896);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01652884517832675));
                c.brake.set(Controller.proportionalFeedforward(0.014049518401577737));

                c.headingFeedback.set(Controller.proportional(3.088049665362645));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03891665827944506, 0.011994782437393527));

                c.linearBrakeCoefficients.set(Matrix.diag(0.044097678658938315, 0.0311163497959337));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002886206347065391, 0.002799734654353717));

                c.maxAchievableForwardVelocity.set(60.83597659030469);
                c.maxAchievableStrafeVelocity.set(51.80594137102797);
                c.naturalForwardDeceleration.set(30.338565921058514);
                c.naturalStrafeDeceleration.set(43.78673514855418);
            }
    );


}