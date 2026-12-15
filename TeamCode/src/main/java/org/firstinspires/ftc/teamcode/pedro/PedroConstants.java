package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class PedroConstants {
    // Copied from BIOBUZZ-League1: retune if the drivetrain or odometry changed
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-72.40 / 25.4);
        c.yPodOffset.set(-96.40 / 25.4);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24782822435374793);
                Controller secondaryTranslationalForward = Controller.proportional(0.09156590680659432);
                Controller primaryTranslationalLateral = Controller.proportional(0.33008740051238605);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12195847439154288);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011479449498235776));
                c.brake.set(Controller.proportionalFeedforward(0.00975753207350041));

                c.headingFeedback.set(Controller.proportional(3.17503580706142));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04809057528217161, 0.003832008088177287));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0860544400447565, 0.07323893845779934));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001588649833419124, 0.001271457930092259));

                c.maxAchievableForwardVelocity.set(85.61205258036675);
                c.maxAchievableStrafeVelocity.set(68.35130488378168);
                c.naturalForwardDeceleration.set(26.787330728700127);
                c.naturalStrafeDeceleration.set(64.19792648127066);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    private PedroConstants() {
    }
}
