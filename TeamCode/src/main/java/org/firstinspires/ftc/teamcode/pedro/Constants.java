package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {
        c.name.set("octoquad");
        c.xPodPort.set(1);
        c.yPodPort.set(0);
        c.ticksPerUnit.set(505.316944406);
        c.xPodOffset.set(-3.14);
        c.yPodOffset.set(-3.72);
        c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        c.headingScalar.set(1.021190333863466);
    });
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3221054262435006);
                Controller secondaryTranslationalForward = Controller.proportional(0.11900934818147023);
                Controller primaryTranslationalLateral = Controller.proportional(0.4459817907426335);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16477835482647862);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01160879172634085));
                c.brake.set(Controller.proportionalFeedforward(0.009867472967389723));

                // 2026-12-04: 30% under the tuner's 4.88 (heading oscillated +-1 deg at ~6 Hz on hold points)
                c.headingFeedback.set(Controller.proportional(3.4));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06836935763439396, 0.002904979527481437));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0969735023430631, 0.054627636941469035));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014754663605576698, 0.0017888090725799116));

                c.maxAchievableForwardVelocity.set(82.47226241687487);
                c.maxAchievableStrafeVelocity.set(66.37798935513828);
                c.naturalForwardDeceleration.set(27.423417416350123);
                c.naturalStrafeDeceleration.set(63.45680507315047);
            }
    );

    public static Follower create(HardwareMap h) {
        return create(h, new SharedOctoQuadLocalizer(h, localizerConfig));
    }

    /** Follower on given localizer. Robot keep localizer for flywheel encoder. */
    public static Follower create(HardwareMap h, SharedOctoQuadLocalizer localizer) {
        return new Follower(
                localizer,
                new LimitedMecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}