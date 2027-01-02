package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath (movement only)", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    // Shared points keep the heading continuous between paths
    private final Pose start  = p.of(135.5288, 133.1083, 0);
    private final Pose point1 = p.of(93.6998, 13.4526, -90);
    private final Pose point2 = p.of(126.6379, 96.3277, 0);
    private final Pose point3 = p.of(85.2394, 130.6626, 90);
    private final Pose point4 = p.of(130.9213, 45.5794, 90);

    // Control points only shape the curves
    private final Pose control1 = p.of(122.8762, 58.1364, 0);
    private final Pose control2 = p.of(125.4776, 40.6692, 0);
    private final Pose control4 = p.of(112.2336, 90.958, 0);

    private Path path1() {
        return curve(start, control1, point1).linear(start, point1);
    }

    private Path path2() {
        return curve(point1, control2, point2).linear(point1, point2);
    }

    private Path path3() {
        return line(point2, point3).linear(point2, point3);
    }

    private Path path4() {
        return curve(point3, control4, point4).linear(point3, point4);
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Ready. Place robot on the start pose and keep it still.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        Path[] paths = { path1(), path2(), path3(), path4() };
        int next = 0;
        follower.follow(paths[next++]);

        while (opModeIsActive()) {
            follower.update();

            // Start the next path once the current one finishes
            if (!follower.isBusy() && next < paths.length) {
                follower.follow(paths[next++]);
            }

            // TeleOp starts from wherever auto left the robot
            tele_base.startPose = follower.pose();

            telemetry.addData("path", "%d / %d", next, paths.length);
            telemetry.addData("x", "%.2f", follower.pose().x());
            telemetry.addData("y", "%.2f", follower.pose().y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("following", follower.isBusy());
            telemetry.update();
        }
    }
}