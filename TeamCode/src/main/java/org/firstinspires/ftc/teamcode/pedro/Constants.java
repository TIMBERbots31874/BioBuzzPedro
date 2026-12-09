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

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.17);// was 6.35
        c.yPodOffset.set(-7.22);// was -6.76
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfigOld = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.19694966050624946);
                Controller secondaryTranslationalForward = Controller.proportional(0.07276763696520791);
                Controller primaryTranslationalLateral = Controller.proportional(0.2467809839979599);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09117897947790832);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01463778109087937));
                c.brake.set(Controller.proportionalFeedforward(0.012442113927247464));

                c.headingFeedback.set(Controller.proportional(3.6124756886119713));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04516655449663614, 0.006421534186047363));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0355134022333415, 0.023428033355363947));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001723145167111934, 0.001998651297447403));

                c.maxAchievableForwardVelocity.set(70.87360342305799);
                c.maxAchievableStrafeVelocity.set(60.698626429738624);
                c.naturalForwardDeceleration.set(30.848086233826987);
                c.naturalStrafeDeceleration.set(59.47743627462667);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2666);
                Controller secondaryTranslationalForward = Controller.proportional(0.0985);
                Controller primaryTranslationalLateral = Controller.proportional(0.3559);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1315);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01611));
                c.brake.set(Controller.proportionalFeedforward(0.0137));

                c.headingFeedback.set(Controller.proportional(4.010));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0431, 0.007055));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0790, 0.0361));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001141, 0.002032));

                c.maxAchievableForwardVelocity.set(64.68);
                c.maxAchievableStrafeVelocity.set(52.67);
                c.naturalForwardDeceleration.set(35.71);
                c.naturalStrafeDeceleration.set(75.09);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}