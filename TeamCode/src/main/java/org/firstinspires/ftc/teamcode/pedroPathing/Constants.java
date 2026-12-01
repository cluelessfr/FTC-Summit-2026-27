package org.firstinspires.ftc.teamcode.pedroPathing;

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
    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontRightName.set("front_right_motor");
        c.backRightName.set("back_right_motor");
        c.backLeftName.set("back_left_motor");
        c.frontLeftName.set("front_left_motor");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-134.77);
        c.yPodOffset.set(-82.95);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.21543787439578374);
                Controller secondaryTranslationalForward = Controller.proportional(0.0795985379832173);
                Controller primaryTranslationalLateral = Controller.proportional(0.2639816831800901);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09753417821455845);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015551526400521612));
                c.brake.set(Controller.proportionalFeedforward(0.01321879744044337));

                c.headingFeedback.set(Controller.proportional(3.568259239482315));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0611014751538203, 0.0035996936270587605));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09009247324570618, 0.07651318596182284));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.762395150625197E-4, 0.0010487080660760702));

                c.maxAchievableForwardVelocity.set(63.12871256704532);
                c.maxAchievableStrafeVelocity.set(53.90367547260458);
                c.naturalForwardDeceleration.set(74.26528407436736);
                c.naturalStrafeDeceleration.set(87.63352329063673);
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