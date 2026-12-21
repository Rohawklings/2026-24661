package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public abstract class AutoBase extends LinearOpMode {
    // ================= PATH CREATOR: paste poses here =================
    // Field inches, heading in degrees. Each alliance shoots at its START.
    private static final PoseFactory POSES = PoseFactory.degrees();
    // Straight: drive(line(A, B).constant(B.heading()), B);
    // Curve:    drive(curve(A, control, B).linear(A, B), B);

    // ================= BLUE =================
    static final Pose BLUE_START = POSES.of(120.5, 131.685, 0);
    static final Pose BLUE_P1 = POSES.of(108.5, 131.685, 0);
    static final Pose BLUE_P2 = POSES.of(108.5, 93.685, 0);
    static final Pose BLUE_P3 = POSES.of(84.5, 93.685, 0);
    static final Pose BLUE_P4 = POSES.of(72.5, 93.685, 0);
    static final Pose BLUE_P5 = POSES.of(72.5, 81.685, 0);
    static final Pose BLUE_PARK = POSES.of(39.5, 81.685, 0);

    private void runBlueRoute() {
        drive(line(BLUE_START, BLUE_P1).constant(BLUE_P1.heading()), BLUE_P1);
        drive(line(BLUE_P1, BLUE_P2).constant(BLUE_P2.heading()), BLUE_P2);
        drive(line(BLUE_P2, BLUE_P3).constant(BLUE_P3.heading()), BLUE_P3);
        drive(line(BLUE_P3, BLUE_P4).constant(BLUE_P4.heading()), BLUE_P4);
        drive(line(BLUE_P4, BLUE_P5).constant(BLUE_P5.heading()), BLUE_P5);
        drive(line(BLUE_P5, BLUE_PARK).constant(BLUE_PARK.heading()), BLUE_PARK);
    }

    // ================= RED =================
    static final Pose RED_START = POSES.of(120.5, 131.685, 0);
    static final Pose RED_P1 = POSES.of(108.5, 131.685, 0);
    static final Pose RED_P2 = POSES.of(108.5, 93.685, 0);
    static final Pose RED_P3 = POSES.of(84.5, 93.685, 0);
    static final Pose RED_P4 = POSES.of(72.5, 93.685, 0);
    static final Pose RED_P5 = POSES.of(72.5, 81.685, 0);
    static final Pose RED_PARK = POSES.of(39.5, 81.685, 0);

    private void runRedRoute() {
        drive(line(RED_START, RED_P1).constant(RED_P1.heading()), RED_P1);
        drive(line(RED_P1, RED_P2).constant(RED_P2.heading()), RED_P2);
        drive(line(RED_P2, RED_P3).constant(RED_P3.heading()), RED_P3);
        drive(line(RED_P3, RED_P4).constant(RED_P4.heading()), RED_P4);
        drive(line(RED_P4, RED_P5).constant(RED_P5.heading()), RED_P5);
        drive(line(RED_P5, RED_PARK).constant(RED_PARK.heading()), RED_PARK);
    }

    // ==================================================================

    static double driveSpeed = 0.6;
    static final boolean SHOOT_IF_AIM_FAILS = true;
    static final long SETTLE_MS = 200;
    static final long MOVE_TIMEOUT_MS = 4000;
    static final long AIM_STEP_MS = 150;

    protected abstract boolean isBlue();

    private Robot robot;
    private Follower follower;
    private String aimStatus = "not run";

    @Override
    public void runOpMode() {
        robot = new Robot(this, isBlue());
        follower = Constants.create(hardwareMap);   // after Robot so Pedro's motor directions apply
        robot.onWait = follower::update;

        tuneSpeed();
        if (isStopRequested()) return;

        robot.zeroGate();
        robot.setDepollinator(false);
        robot.idleShooter();

        Pose start = isBlue() ? BLUE_START : RED_START;
        follower.setPose(start);
        follower.update();

        aimAndShoot(start);
        turnTo(start);
        if (isBlue()) runBlueRoute();
        else runRedRoute();

        while (opModeIsActive()) {
            robot.tick();
            telemetry.addData("Aim", aimStatus);
            telemetry.addData("Pose", "%.1f, %.1f", follower.pose().x(), follower.pose().y());
            telemetry.update();
        }
        follower.stop();
        robot.intake.setPower(0);
        robot.stopShooter();
    }

    /** D-pad left/right changes drive speed during init. */
    private void tuneSpeed() {
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpadRightWasPressed()) driveSpeed = Math.min(1.0, driveSpeed + 0.05);
            if (gamepad1.dpadLeftWasPressed()) driveSpeed = Math.max(0.1, driveSpeed - 0.05);
            telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
            telemetry.addData("Battery", "%.2f V", robot.startVoltage);
            telemetry.addData("Speed (d-pad left/right)", "%.2f", driveSpeed);
            telemetry.update();
        }
    }

    /** Follows one path, then holds its end pose. */
    private void drive(Path path, Pose end) {
        if (!opModeIsActive()) return;
        follower.follow(path.with(Constants.foresightConfig.maxPathSpeed.at(driveSpeed)));
        ElapsedTime timer = new ElapsedTime();
        do {
            robot.tick();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < MOVE_TIMEOUT_MS);
        follower.hold(end);
        robot.pause(SETTLE_MS);
    }

    private void turnTo(Pose target) {
        follower.hold(target);
        robot.waitWhile(() -> {
            double diff = target.heading() - follower.pose().heading();
            return Math.abs(Math.atan2(Math.sin(diff), Math.cos(diff))) > Math.toRadians(2);
        }, MOVE_TIMEOUT_MS);
        robot.pause(SETTLE_MS);
    }

    /** Aims by giving Pedro a new heading to hold, so Pedro does all the driving. */
    private boolean aim(Pose spot) {
        follower.hold(spot);
        ElapsedTime timer = new ElapsedTime();
        while (robot.running() && timer.milliseconds() < Robot.AIM_TIMEOUT_MS) {
            Double error = robot.readBearing();
            if (error == null) return false;
            if (Math.abs(error) <= Robot.AIM_TOLERANCE_DEG) return true;

            double heading = follower.pose().heading() - Math.toRadians(error);
            follower.hold(new Pose(spot.x(), spot.y(), heading));
            robot.pause(AIM_STEP_MS);
        }
        return false;
    }

    private void aimAndShoot(Pose spot) {
        if (!opModeIsActive()) return;
        boolean aimed = aim(spot);
        aimStatus = aimed ? "OK" : "FAILED, tags seen: " + robot.limelight.getTagCount();
        if (aimed || SHOOT_IF_AIM_FAILS) robot.shoot(robot.targetDistance());
    }
}
