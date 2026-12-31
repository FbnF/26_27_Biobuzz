package org.firstinspires.ftc.teamcode.pedro;

import static java.lang.Double.NaN;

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
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.028306834810362086);
        c.yPodOffset.set(-2.514088848444421);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5069084469593548);
                Controller secondaryTranslationalForward = Controller.proportional(0.1872891263083199);
                Controller primaryTranslationalLateral = Controller.proportional(1.2363025740493436);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4567807664980467);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012168980637708191));
                c.brake.set(Controller.proportionalFeedforward(0.010343633542051962));

                c.headingFeedback.set(Controller.proportional(9.880867684295442));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07898116130911223, 0.00873903428284921));

                c.linearBrakeCoefficients.set(Matrix.diag(0.23011552834618473, 0.05240920743780075));
                c.quadraticBrakeCoefficients.set(Matrix.diag(5.338941910280654E-5, 0.0026409052898214193));

                c.maxAchievableForwardVelocity.set(76.11008629573095);
                c.maxAchievableStrafeVelocity.set(57.30755655053482);
                c.naturalForwardDeceleration.set(27.09319209496095);
                c.naturalStrafeDeceleration.set(78.9015093174772);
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