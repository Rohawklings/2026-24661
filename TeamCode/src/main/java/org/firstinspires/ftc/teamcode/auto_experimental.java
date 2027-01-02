package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Experimental 2.5 Tip (Harold Blue)")
public class auto_experimental extends LinearOpMode {
    ftc_2025_functions fns = new ftc_2025_functions();

    static double FIRST_HEADING_DEG = 0;   // right turn from the 90 deg start
    static double A_FORWARD_IN = 4;   // forward drive at the first depollinate spot
    static double B_FORWARD_IN = 5;   // forward drive at the second depollinate spot
    static double DEPOL_RETRACTED = 0.1;
    static double DEPOL_DEPLOYED = 0.5;
    static long DEPOL_MS = 500;
    static long INTAKE_MS = 1200;

    static double SHOT_RPM_OFFSET = 50.0;
    static boolean SHOOT_IF_AIM_FAILS = true;
    static double DRIVE_SPEED = 0.6;
    static long SETTLE_MS = 200;
    static long MOVE_TIMEOUT_MS = 4000;
    static long PATH_TIMEOUT_MS = 7000;
    static long SPINUP_TIMEOUT_MS = 2000;

    private Follower follower;
    private TelemetryCsv csv;
    private DcMotor[] drive;
    private DcMotorEx shoot;
    private DcMotor intake, gate;
    private Servo depol1, depol2;
    private Limelight lime;
    private String aimStatus = "not run";
    private int boostCount = 0;
    private boolean boostArmed = false;
    private boolean gateHold = false;
    private int gateHoldTarget = 0;

    protected boolean isBlue() {
        return true;
    }

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "RBmotor");
        drive = new DcMotor[]{frontLeft, frontRight, backLeft, backRight};
        shoot = DualShooter.create(hardwareMap);   // outtake + outtake2
        intake = hardwareMap.get(DcMotor.class, "intake");
        gate = hardwareMap.get(DcMotor.class, "transfer");
        depol1 = hardwareMap.get(Servo.class, "depop");
        depol2 = hardwareMap.get(Servo.class, "depop2");
        VoltageSensor battery = hardwareMap.get(VoltageSensor.class, "Control Hub");

        lime = new Limelight(hardwareMap, 0);
        lime.setAlliance(isBlue() ? 1 : 2);

        for (DcMotor m : drive) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                frontLeft, frontRight, backLeft, backRight, shoot, intake, gate);
        follower = Constants.create(hardwareMap);
        fns.adjust_power(battery.getVoltage(), telemetry);

        telemetry.addLine("Experimental auto ready. 4 preloaded.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        csv = new TelemetryCsv(this, "auto_experimental", follower, lime);
        csv.start();

        fns.zero_gate(gate, intake, shoot);   // unjam, push into the hard stop, zero
        closeGate();
        setDepol(DEPOL_RETRACTED);

        PoseFactory pf = PoseFactory.degrees();
        Pose start = pf.of(56, 8, 90);
        Pose path1End = pf.of(6.969, 8.1742, 90);   // only sets the first drive's length

        // Pedro visualizer points
        Pose path1 = pf.of(116.3622, 13.4526, -90);          //       Pose path1 = pf.of(116.3622, 13.4526, -90);
        Pose path1Control1 = pf.of(87.1858, 58.1364, 180);   // was x = 122.8762
        Pose point2Start = pf.of(116.3622, 13.4526, 0);      // must match the new path1 end
        Pose point2 = pf.of(126.6379, 96.3277, 0);
        Pose point2Control1 = pf.of(125.4776, 40.6692, 0);
        Pose point3Start = pf.of(126.6379, 96.3277, 0);
        Pose point3 = pf.of(85.2394, 130.6626, 90);
        Pose point4Start = pf.of(85.2394, 130.6626, 0);
        Pose point4 = pf.of(130.9213, 45.5794, 90);
        Pose point4Control1 = pf.of(112.2336, 90.958, 0);

        follower.setPose(start);
        follower.update();

        // 1) Shoot the preload
        aimAndShoot(start);
        turnTo(start);

        // 2) Turn right, drive forwards while intaking
        double dist = Math.hypot(path1End.x() - start.x(), path1End.y() - start.y());
        Pose turned = pf.of(start.x(), start.y(), FIRST_HEADING_DEG);
        Pose pickup = towardIntake(turned, FIRST_HEADING_DEG, -dist);   // negative = forwards
        turnTo(turned);
        intake.setPower(1.0);
        moveTo(turned, pickup);
        holdFor(INTAKE_MS);
        intake.setPower(0);

        // 3) Visualizer move 1 (starts where the robot is, not at the visualizer's start point)
        followCurve(pickup, path1Control1, path1);
        aimAndShoot(path1);
        turnTo(path1);

        // 4) Depollinate, then shoot
        depollinate(path1, towardIntake(path1, -90, -A_FORWARD_IN), path1);
        aimAndShoot(path1);
        turnTo(path1);

        // 5) Visualizer move 2, then depollinate
        turnTo(point2Start);
        followCurve(point2Start, point2Control1, point2);
        depollinate(point2, towardIntake(point2, 0, -B_FORWARD_IN), point2);

        // 6) Visualizer move 3, then shoot
        followLine(point3Start, point3);
        aimAndShoot(point3);
        turnTo(point3);

        // 7) Visualizer move 4: park
        turnTo(point4Start);
        followCurve(point4Start, point4Control1, point4);

        while (opModeIsActive()) {
            tick();
            telemetry.addData("Aim", aimStatus);
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", follower.pose().x(),
                    follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        follower.stop();
        intake.setPower(0);
        shoot.setPower(0);
        csv.close();
    }

    private Pose towardIntake(Pose from, double headingDeg, double inches) {
        double h = Math.toRadians(headingDeg);
        return PoseFactory.degrees().of(from.x() - inches * Math.cos(h),
                from.y() - inches * Math.sin(h), headingDeg);
    }

    private void depollinate(Pose from, Pose pushTo, Pose retreat) {
        if (!opModeIsActive()) return;
        setDepol(DEPOL_DEPLOYED);
        holdFor(DEPOL_MS);
        intake.setPower(1.0);
        moveTo(from, pushTo);
        holdFor(INTAKE_MS);
        moveTo(pushTo, retreat);
        intake.setPower(0);
        setDepol(DEPOL_RETRACTED);
        holdFor(DEPOL_MS);
    }

    private void setDepol(double position) {
        depol1.setPosition(position);
        depol2.setPosition(position);
    }

    private void tick() {
        follower.update();
        enforceGate();
    }

    private void followLine(Pose from, Pose to) {
        if (!opModeIsActive()) return;
        Path path = Paths.line(from, to)
                .linear(from, to)
                .with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED));
        run(path, to, PATH_TIMEOUT_MS);
    }

    private void followCurve(Pose from, Pose control, Pose to) {
        if (!opModeIsActive()) return;
        Path path = Paths.curve(from, control, to)
                .linear(from, to)
                .with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED));
        run(path, to, PATH_TIMEOUT_MS);
    }

    private void moveTo(Pose from, Pose to) {
        if (!opModeIsActive()) return;
        if (Math.hypot(to.x() - from.x(), to.y() - from.y()) < 1) {
            follower.hold(to);
            holdFor(SETTLE_MS);
            return;
        }
        Path path = Paths.line(from, to)
                .constant(to.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED));
        run(path, to, MOVE_TIMEOUT_MS);
    }

    private void run(Path path, Pose end, long timeoutMs) {
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        do {
            tick();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < timeoutMs);
        follower.hold(end);
        holdFor(SETTLE_MS);
    }

    private void turnTo(Pose target) {
        follower.hold(target);
        ElapsedTime timer = new ElapsedTime();
        double error;
        do {
            tick();
            double diff = target.heading() - follower.pose().heading();
            error = Math.abs(Math.atan2(Math.sin(diff), Math.cos(diff)));
        } while (opModeIsActive() && error > Math.toRadians(2)
                && timer.milliseconds() < MOVE_TIMEOUT_MS);
        holdFor(SETTLE_MS);
    }

    private void holdFor(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            tick();
        }
    }

    private void aimAndShoot(Pose spot) {
        if (!opModeIsActive()) return;
        csv.event("aim and shoot start");
        intake.setPower(0);

        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
        ftc_2025_functions.AimResultPair result = fns.auto_aim(
                isBlue(), true, drive[0], drive[1], drive[2], drive[3],
                lime, telemetry, gamepad1);
        boolean aimed = result.isSuccess();
        aimStatus = aimed ? "OK" : "FAILED, tags seen: " + lime.getTagCount();
        csv.state = "aim " + aimStatus;
        csv.event("aim finished");
        follower.update();

        follower.hold(new Pose(spot.x(), spot.y(), follower.pose().heading()));
        holdFor(SETTLE_MS);
        if (!aimed && !SHOOT_IF_AIM_FAILS) return;

        double dist = fns.get_dist_safe(lime, true);
        double shotRpm = Math.max(0, fns.rpm_for_distance(dist) - SHOT_RPM_OFFSET);
        csv.state = "aim " + aimStatus + " shotDist=" + dist + " shotRpm=" + shotRpm;

        // reversePulse();
        fns.set_shooter_speed(shotRpm, true, shoot, telemetry, gamepad1);

        double targetTps = fns.convert_rpm_to_tps(shotRpm);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && shoot.getVelocity() < 0.95 * targetTps
                && timer.milliseconds() < SPINUP_TIMEOUT_MS) {
            tick();
        }
        feedAllBalls(shotRpm);
    }

    private void reversePulse() {
        shoot.setVelocity(0);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && Math.abs(shoot.getVelocity()) > 100
                && t.milliseconds() < tele_base.REVERSE_SETTLE_MS) {
            tick();
        }
        shoot.setPower(0);
        shoot.setDirection(DcMotorSimple.Direction.REVERSE);
        shoot.setPower(tele_base.REVERSE_SHOOT_POWER);
        intake.setPower(-tele_base.REVERSE_INTAKE_POWER);
        t.reset();
        while (opModeIsActive() && t.milliseconds() < tele_base.REVERSE_MS) {
            tick();
        }
        shoot.setPower(0);
        shoot.setVelocity(0);
        shoot.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setPower(0);
    }

    private void feedAllBalls(double baseRpm) {
        boostCount = 0;
        boostArmed = false;
        openGate();
        waitForGate();

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < tele_base.AUTO_FEED_MS) {
            intake.setPower(1.0);
            tick();
            stackBoost(baseRpm);
        }

        shoot.setVelocity(0);
        shoot.setPower(0);
        intake.setPower(0);
        closeGate();
        waitForGate();
    }

    private void stackBoost(double baseRpm) {
        double curRpm = baseRpm * (1 + (tele_base.RECOVERY_BOOST - 1) * boostCount);
        double curTps = fns.convert_rpm_to_tps(curRpm);
        double vel = shoot.getVelocity();
        if (boostArmed) {
            if (vel < tele_base.DIP_FRACTION * curTps && boostCount < tele_base.MAX_BOOST_STEPS) {
                boostCount++;
                fns.set_shooter_speed(baseRpm * (1 + (tele_base.RECOVERY_BOOST - 1) * boostCount),
                        false, shoot, telemetry, gamepad1);
                boostArmed = false;
            }
        } else if (vel >= tele_base.RECOVER_FRACTION * curTps) {
            boostArmed = true;
        }
    }

    private void openGate() {
        fns.lift_gate(false, gate, intake);
        captureGateTarget();
    }

    private void closeGate() {
        fns.close_gate(gate);
        captureGateTarget();
    }

    private void captureGateTarget() {
        gateHoldTarget = gate.getTargetPosition();
        gateHold = true;
    }

    private void enforceGate() {
        if (!gateHold) return;
        if (gate.getTargetPosition() != gateHoldTarget) gate.setTargetPosition(gateHoldTarget);
        if (gate.getMode() != DcMotor.RunMode.RUN_TO_POSITION)
            gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (Math.abs(gate.getPower() - tele_base.GATE_HOLD_POWER) > 0.001)
            gate.setPower(tele_base.GATE_HOLD_POWER);
    }

    private void waitForGate() {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && gate.isBusy() && t.milliseconds() < tele_base.GATE_MOVE_TIMEOUT_MS) {
            follower.update();
        }
    }
}