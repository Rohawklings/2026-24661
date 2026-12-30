package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Visualizer Paths")
public class VisualizerAuto extends LinearOpMode {
    static double DRIVE_SPEED = 0.4;       // start slow, raise once the paths look right
    static long PATH_TIMEOUT_MS = 7000;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(135.5288, 133.1083, 0);
    private final Pose path1 = poseFactory.of(93.6998, 13.4526, -90);
    private final Pose path1Control1 = poseFactory.of(122.8762, 58.1364, 0);
    private final Pose point2Start = poseFactory.of(93.6998, 13.4526, 0);
    private final Pose point2 = poseFactory.of(126.6379, 96.3277, 0);
    private final Pose point2Control1 = poseFactory.of(125.4776, 40.6692, 0);
    private final Pose point3Start = poseFactory.of(126.6379, 96.3277, 0);
    private final Pose point3 = poseFactory.of(85.2394, 130.6626, 90);
    private final Pose point4Start = poseFactory.of(85.2394, 130.6626, 0);
    private final Pose point4 = poseFactory.of(130.9213, 45.5794, 90);
    private final Pose point4Control1 = poseFactory.of(112.2336, 90.958, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    @Override
    public void runOpMode() {
        setupMotor("LUmotor", DcMotor.Direction.REVERSE);
        setupMotor("RUmotor", DcMotor.Direction.FORWARD);
        setupMotor("LBmotor", DcMotor.Direction.REVERSE);
        setupMotor("RBmotor", DcMotor.Direction.FORWARD);

        follower = Constants.create(hardwareMap);   // created last so Pedro's motor settings apply
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Place the robot at the visualizer start, facing 0 degrees.");
        telemetry.update();
        waitForStart();

        run(path1(), path1);
        run(path2(), point2);
        run(path3(), point3);
        run(path4(), point4);

        while (opModeIsActive()) {
            follower.update();   // hold the last spot
        }
        follower.stop();
    }

    private void setupMotor(String name, DcMotor.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void run(Path path, Pose end) {
        if (!opModeIsActive()) return;
        follower.follow(path.with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED)));
        ElapsedTime timer = new ElapsedTime();
        do {
            follower.update();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < PATH_TIMEOUT_MS);
        follower.hold(end);
    }
}