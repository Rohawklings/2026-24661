package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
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

import java.util.OptionalDouble;

public class Constants {
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        
            c.name.set("odo");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(1.9680523309181994);
            c.yPodOffset.set(-1.8528067220853068);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);

    });

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LUmotor");
        c.frontRightName.set("RUmotor");
        c.backLeftName.set("LBmotor");
        c.backRightName.set("RBmotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25471159999947734);
                Controller secondaryTranslationalForward = Controller.proportional(0.09410913018050664);
                Controller primaryTranslationalLateral = Controller.proportional(0.30933707825896317);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11429178477772538);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017376130521477115));
                c.brake.set(Controller.proportionalFeedforward(0.014769710943255547));

                c.headingFeedback.set(Controller.proportional(4.238281749314643));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05228599068317387, 0.005084073363626647));

                c.linearBrakeCoefficients.set(Matrix.diag(0.04763863464329824, 0.047226690410745106));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0023728174528321855, 0.0018893035298366135));

                c.maxAchievableForwardVelocity.set(60.19062011122041);
                c.maxAchievableStrafeVelocity.set(50.05222745580139);
                c.naturalForwardDeceleration.set(41.27870143257034);
                c.naturalStrafeDeceleration.set(64.54566864127642);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h,localizerConfig),new Mecanum(h,drivetrainConfig),  new Foresight(foresightConfig));
    }
}