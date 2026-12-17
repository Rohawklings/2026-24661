package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;


public abstract class auto_base extends LinearOpMode {
    ftc_2025_functions fns = new ftc_2025_functions();

    // ---- Route, in inches from the start spot (+x forward, +y left) ----
    // Measure these with the "Auto Measure" OpMode.
    static final double SHOOT_X = 6;    // small drive forward to the shooting spot
    static final double SIDE_Y  = 12;   // step left, short of the flower
    static final double PARK_X  = 48;   // forward until beside the parking zone
    static final double PARK_Y  = 36;   // left into the parking zone

    // ---- Other tunables ----
    static final double DRIVE_SPEED       = 0.6;
    static final double DEPOL_RETRACTED   = 0.1;
    static final long   SETTLE_MS         = 200;
    static final long   MOVE_TIMEOUT_MS   = 4000;
    static final long   FEED_MS           = 2000;   // gate open + intake on, long enough for all 4
    static final long   GATE_TIMEOUT_MS   = 1500;
    static final long   SPINUP_TIMEOUT_MS = 2000;
    static final double PRESPIN_SCALE     = 0.95;

    private Follower follower;
    private DcMotor[] drive;
    private DcMotorEx shoot;
    private DcMotor intake, gate;
    private Limelight lime;
    private double powerAdj;
    private String aimStatus = "not run";

    /** true = blue alliance, false = red. */
    protected abstract boolean isBlue();

    @Override
    public void runOpMode() {
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor backLeft   = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor backRight  = hardwareMap.get(DcMotor.class, "RBmotor");
        drive  = new DcMotor[]{frontLeft, frontRight, backLeft, backRight};
        shoot  = hardwareMap.get(DcMotorEx.class, "outtake");
        intake = hardwareMap.get(DcMotor.class, "intake");
        gate   = hardwareMap.get(DcMotor.class, "transfer");
        Servo depol1 = hardwareMap.get(Servo.class, "depop");
        Servo depol2 = hardwareMap.get(Servo.class, "depop2");
        VoltageSensor battery = hardwareMap.get(VoltageSensor.class, "Control Hub");

        lime = new Limelight(hardwareMap, 0);
        lime.setAlliance(isBlue() ? 1 : 2);

        for (DcMotor m : drive) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                frontLeft, frontRight, backLeft, backRight, shoot, intake, gate);
        follower = Constants.create(hardwareMap);   // created last so Pedro's motor directions apply

        powerAdj = fns.adjust_power(battery.getVoltage(), telemetry);

        telemetry.addLine("Ready. 4 preloaded, gate closed.");
        telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        fns.zero_gate(gate);
        depol1.setPosition(DEPOL_RETRACTED);
        depol2.setPosition(DEPOL_RETRACTED);

        Pose start      = new Pose(0, 0, 0);
        Pose shootSpot  = new Pose(SHOOT_X, 0, 0);
        Pose sideSpot   = new Pose(SHOOT_X, SIDE_Y, 0);
        Pose besidePark = new Pose(PARK_X, SIDE_Y, 0);
        Pose park       = new Pose(PARK_X, PARK_Y, 0);

        follower.setPose(start);
        follower.update();

        // Spin up while driving so the first shot is quicker
        fns.set_shooter_speed(fns.near_shot_shooter_rpm * PRESPIN_SCALE,
                false, shoot, telemetry, gamepad1);

        // 1) Forward a little
        moveTo(start, shootSpot);

        // 2) Auto aim and shoot all 4
        aimAndShoot(shootSpot);
        turnTo(shootSpot);   // face the starting direction again
        shoot.setVelocity(0);
        shoot.setPower(0);

        // 3) Left a bit, clear of the flower
        moveTo(shootSpot, sideSpot);

        // 4) Forward until beside the parking zone
        moveTo(sideSpot, besidePark);

        // 5) Left into the parking zone
        moveTo(besidePark, park);

        // Hold the parking spot until auto ends
        while (opModeIsActive()) {
            follower.update();
            telemetry.addData("Aim", aimStatus);
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", follower.pose().x(),
                    follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        follower.stop();
        intake.setPower(0);
        shoot.setPower(0);
    }

    // ---- Movement helpers (all keep follower.update() running) ----

    /** Follow a straight line, then keep holding the end point. */
    private void moveTo(Pose from, Pose to) {
        if (!opModeIsActive()) return;
        if (Math.hypot(to.x() - from.x(), to.y() - from.y()) >= 1) {
            Path path = Paths.line(from, to)
                    .constant(to.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED));
            follower.follow(path);
            ElapsedTime timer = new ElapsedTime();
            do {
                follower.update();
            } while (opModeIsActive() && follower.isBusy()
                    && timer.milliseconds() < MOVE_TIMEOUT_MS);
        }
        follower.hold(to);
        holdFor(SETTLE_MS);
    }

    private void turnTo(Pose target) {
        follower.hold(target);
        ElapsedTime timer = new ElapsedTime();
        double error;
        do {
            follower.update();
            double diff = target.heading() - follower.pose().heading();
            error = Math.abs(Math.atan2(Math.sin(diff), Math.cos(diff)));
        } while (opModeIsActive() && error > Math.toRadians(2)
                && timer.milliseconds() < MOVE_TIMEOUT_MS);
        holdFor(SETTLE_MS);
    }

    /** Wait while actively holding position (use instead of sleep). */
    private void holdFor(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            follower.update();
        }
    }

    // ---- Vision and shooting ----

    private void aimAndShoot(Pose spot) {
        if (!opModeIsActive()) return;

        // Release Pedro's hold the same way teleop does, then run the teleop auto aim
        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
        ftc_2025_functions.AimResultPair result = fns.auto_aim(
                isBlue(), true, drive[0], drive[1], drive[2], drive[3],
                lime, telemetry, gamepad1);
        aimStatus = result.isSuccess() ? "OK" : "FAILED, tags seen: " + lime.getTagCount();
        follower.update();

        // Keep the aimed heading, but return to the spot if aiming or a push moved us
        follower.hold(new Pose(spot.x(), spot.y(), follower.pose().heading()));
        holdFor(SETTLE_MS);

        double dist = fns.get_dist_safe(lime, true);
        double rpm = fns.rpm_for_distance(dist);
        telemetry.addData("Aim", aimStatus);
        telemetry.addData("Shot dist / rpm", "%.2f / %.0f", dist, rpm);
        telemetry.update();

        shootAll(rpm);
    }

    /** Spin up, open the gate once, run the intake until all pollens are fed, then close. */
    private void shootAll(double rpm) {
        intake.setPower(0);
        fns.set_shooter_speed(rpm, false, shoot, telemetry, gamepad1);

        double targetTps = fns.convert_rpm_to_tps(rpm);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && shoot.getVelocity() < 0.95 * targetTps
                && timer.milliseconds() < SPINUP_TIMEOUT_MS) {
            follower.update();
        }

        fns.lift_gate(false, gate, intake);
        timer.reset();
        while (opModeIsActive() && gate.isBusy() && timer.milliseconds() < GATE_TIMEOUT_MS) {
            follower.update();
        }

        double feedPower = fns.shoot_trigger_intake_pwr * powerAdj;
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < FEED_MS) {
            intake.setPower(feedPower);
            follower.update();
        }

        intake.setPower(0);
        fns.close_gate(gate);
        timer.reset();
        while (opModeIsActive() && gate.isBusy() && timer.milliseconds() < GATE_TIMEOUT_MS) {
            follower.update();
        }
    }
}