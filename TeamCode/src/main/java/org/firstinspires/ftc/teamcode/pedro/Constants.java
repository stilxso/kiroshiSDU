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
    private static boolean imuCalibrated = false;

    public static Follower create(HardwareMap h) {
        PinpointLocalizer.ResetMode prev = localizerConfig.resetMode.get();
        localizerConfig.resetMode.set(imuCalibrated ? PinpointLocalizer.ResetMode.NONE : PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
        PinpointLocalizer localizer;
        try {
            localizer = new PinpointLocalizer(h, localizerConfig);
        } finally {
            localizerConfig.resetMode.set(prev);
        }
        imuCalibrated = true;

        return new Follower(
                localizer,
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );

    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lfd");
        c.frontRightName.set("rfd");
        c.backLeftName.set("lbd");
        c.backRightName.set("rbd");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.4215);
        c.yPodOffset.set(-2.6968);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.342590483050908);
                Controller secondaryTranslationalForward = Controller.proportional(0.12657802930100834);
                Controller primaryTranslationalLateral = Controller.proportional(0.40735435947961685);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15050655111876657);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01098520567075028));
                c.brake.set(Controller.proportionalFeedforward(0.009337424820137738));

                c.headingFeedback.set(Controller.proportional(3.287748149592532));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07174338780747581, 0.005695365941449076));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0735972123730405, 0.10592354859204668));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0023545375418239983, 0.0014024549556936898));

                c.maxAchievableForwardVelocity.set(84.38217995349797);
                c.maxAchievableStrafeVelocity.set(60.47827415607346);
                c.naturalForwardDeceleration.set(33.82871254368956);
                c.naturalStrafeDeceleration.set(63.36119283248553);
            }
    );
}