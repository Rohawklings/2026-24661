package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;


/** Push the robot by hand and read how far it is from where you pressed start. */
@TeleOp(name = "Auto Measure", group = "Tuning")
public class auto_measure extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        // Let the wheels roll freely while pushing
        for (String name : new String[]{"LUmotor", "RUmotor", "LBmotor", "RBmotor"}) {
            hardwareMap.get(DcMotor.class, name)
                    .setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("Put the robot on the auto start spot, then press start.");
        telemetry.update();
        waitForStart();

        follower.setPose(new Pose(0, 0, 0));

        while (opModeIsActive()) {
            follower.update();
            telemetry.addData("x (forward, in)", "%.1f", follower.pose().x());
            telemetry.addData("y (left, in)", "%.1f", follower.pose().y());
            telemetry.addData("heading (deg)", "%.0f", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }
}