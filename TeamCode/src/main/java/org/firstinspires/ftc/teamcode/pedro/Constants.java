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


    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("fl");
                c.backLeftName.set("bl");
                c.frontRightName.set("fr");
                c.backRightName.set("br");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pin");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.MM);
                c.xPodOffset.set(-76.74502);
                c.yPodOffset.set(-99.24);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);

            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.33697984047905866);
                Controller secondaryTranslationalForward = Controller.proportional(0.1245050467898406);
                Controller primaryTranslationalLateral = Controller.proportional(0.6694863189333567);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2473573058419669);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011378773654509195));
                c.brake.set(Controller.proportionalFeedforward(0.009671957606332816));

                c.headingFeedback.set(Controller.proportional(2.7662046217273946));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.08014637583379632, 0.0034964499782989835));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1273225702296038, 0.08417665233776102));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012426256154149217, 0.0015211215770067812));

                c.maxAchievableForwardVelocity.set(84.70039432966054);
                c.maxAchievableStrafeVelocity.set(69.27321453296979);
                c.naturalForwardDeceleration.set(45.25638893723577);
                c.naturalStrafeDeceleration.set(62.03040283205199);
            }
    );
    public static Follower create(HardwareMap h) {

        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, driveConfig),
                new Foresight(foresightConfig)
        );
    }
}