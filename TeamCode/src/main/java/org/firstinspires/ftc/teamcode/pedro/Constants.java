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
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("goBildaPP");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(5.709);
        c.yPodOffset.set(0.0);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.2180539709188358);
//                Controller secondaryTranslationalForward = Controller.proportional(0.08056511574509853);
//                Controller primaryTranslationalLateral = Controller.proportional(0.3228747687596547);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.11929359968397855);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.018620086345097132));
//                c.brake.set(Controller.proportionalFeedforward(0.01582707339333256));
//
//                c.headingFeedback.set(Controller.proportional(3.8900433759098574));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04535466988471399, 0.004660094984604199));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.07310366027402186, 0.059911582796495416));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012163923375751522, 0.0010983352012845905));
//
//                c.maxAchievableForwardVelocity.set(59.0458751737083);
//                c.maxAchievableStrafeVelocity.set(47.968990325149655);
//                c.naturalForwardDeceleration.set(32.99930023335289);
//                c.naturalStrafeDeceleration.set(68.50511144146368);
//            }
//    );


    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23277322996767655);
                Controller secondaryTranslationalForward = Controller.proportional(0.08600348865779978);
                Controller primaryTranslationalLateral = Controller.proportional(0.3229300698568472);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11931403196171864);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017155500150782172));
                c.brake.set(Controller.proportionalFeedforward(0.014582175128164846));

                c.headingFeedback.set(Controller.proportional(3.168062962879875));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.052451343735170436, 0.003140019804066114));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06390140095381648, 0.07338096589809043));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013909464256092324, 0.0011250473454895366));

                c.maxAchievableForwardVelocity.set(63.337389686631994);
                c.maxAchievableStrafeVelocity.set(51.376823185047975);
                c.naturalForwardDeceleration.set(37.17999408238436);
                c.naturalStrafeDeceleration.set(57.12825175840332);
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