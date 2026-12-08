package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;
import java.util.List;
import java.util.Map;


@TeleOp(name = "2025-retrofit", group = "TeleOp")
public class tele_red extends LinearOpMode {
    ftc_2025_functions ftc_fns = new ftc_2025_functions();
    private ElapsedTime zeroGateTimer = new ElapsedTime();

    public static volatile boolean abort = false;
    private volatile boolean abortRequested = false;

    static final double SHOOTER_SCALE = 0.85;

    static final double INTAKE_IDLE_POWER = 0.0;

    double shoot_trigger = 0;
    double spitout_trigger = 0;
    boolean shoot_toggle = false;
    boolean gate_zeroed = false;
    private boolean intakeHeldPrev = false;

    private int shootState = 0;
    private boolean shootTriggerPrev = false;
    private ElapsedTime shootTimer = new ElapsedTime();
    static final double GATE_OPEN_TIMEOUT_MS = 700;
    static final double SHOOT_FEED_MS = 600;
    static final double SHOOT_SETTLE_MS = 50;
    static final double TRIGGER_DEADBAND = 0.05;

    private int manualZeroState = 0;
    private ElapsedTime manualZeroTimer = new ElapsedTime();
    static final double MANUAL_ZERO_MS = 1500;
    static final double MANUAL_ZERO_STALL_MS = 250;
    static final double MANUAL_ZERO_MAX_TRAVEL = 1.5;

    private Follower follower;
    private  final PoseFactory p = PoseFactory.radians();
    public static Pose startPose;
    private boolean automatedDrive;
    private long depolStart=0;
    static final long DEPOL_SPINUP_TIME=3000;

    static final long TELEMETRY_INTERVAL_MS = 200;
    private long nextTelemetryMs = 0;
    private ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0, maxLoopMs = 0;
    private int loopCount = 0;
    private long hideTelemetryUntil = 0;
    private String lastAction = "none";
    private double lastActionAt = 0;
    private int aimAttempts = 0, aimSuccesses = 0, shotCount = 0;
    private boolean lastAimSuccess = false;
    private double lastShotDist = 0, lastShotRpm = 0;
    private int pipeline=1;

    private void mark(String action) {
        lastAction = action;
        lastActionAt = getRuntime();
    }

    public Limelight lime;
    public Path parkingPath() {
        Pose currentPose = follower.pose();
        Pose targetPose = new Pose(45.15, 85.64, Math.toRadians(90));

        return Paths.line(currentPose, targetPose)
                .linear(currentPose.heading(), Math.toRadians(90), 0.8);
    }

    @Override
    public void runOpMode()  {
        abort = false;
        abortRequested = false;

        DcMotor FrontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor FrontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor BackLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor BackRight = hardwareMap.get(DcMotor.class, "RBmotor");
        DcMotorEx Shoot = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotor Intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor Gate = hardwareMap.get(DcMotor.class, "transfer");
        Servo depollinator= hardwareMap.get(Servo.class, "depop");
        VoltageSensor ControlHub_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
       //1 is red_close, 2 is blue_close, 3 is red_far 4 is blue_far
        lime = new Limelight( hardwareMap, pipeline) ;

        DcMotorEx gateEx = (DcMotorEx) Gate;
        DcMotorEx intakeEx = (DcMotorEx) Intake;

        List<DcMotor> allMotors = Arrays.asList(
                FrontLeft, FrontRight, BackLeft, BackRight
        );
        allMotors.forEach(motor -> {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        });

        ftc_fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                FrontLeft, FrontRight, BackLeft, BackRight,
                Shoot, Intake, Gate
        );

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        double curr_vol = ControlHub_VoltageSensor.getVoltage();
        double power_adj = ftc_fns.adjust_power(curr_vol, telemetry);

        follower = Constants.create(hardwareMap);
        follower.setPose(
                startPose == null ? p.of(120.5, 131.685, Math.toRadians(0)) : startPose);
        follower.update();
        waitForStart();

        depollinator.setPosition(0.1);

        Thread watchdog = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !isStopRequested()) {
                if (gamepad1.start && gamepad1.back) {
                    abort = true;
                    abortRequested = true;
                }
                try { Thread.sleep(20); } catch (InterruptedException e) { return; }
            }
        });
        watchdog.start();

        follower.manual();
        loopTimer.reset();
        while (opModeIsActive()) {

            if (abortRequested) {
                FrontLeft.setPower(0); FrontRight.setPower(0);
                BackLeft.setPower(0);  BackRight.setPower(0);
                Shoot.setPower(0);
                Intake.setPower(0);
                follower.manual();
                automatedDrive = false;
                shootState = 0;
                manualZeroState = 0;
                shootTriggerPrev = false;
                shoot_toggle = false;
                depollinator.setPosition(0.1);
                depolStart = 0;
                ftc_fns.close_gate(Gate);
                abort = false;
                abortRequested = false;
                mark("ABORT: soft reset");
                continue;
            }
            if(gamepad1.bWasPressed()){
                pipeline=(pipeline+1)%5;
                if(pipeline==0)pipeline=1;
            }
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopCount++ > 5) maxLoopMs = Math.max(maxLoopMs, loopMs);

            long nowMs = System.currentTimeMillis();
            if (nowMs >= hideTelemetryUntil && nowMs >= nextTelemetryMs) {
                nextTelemetryMs = nowMs + TELEMETRY_INTERVAL_MS;

                telemetry.addLine("=== SYSTEM ===");
                telemetry.addData("Loop ms / max / Hz", "%.1f / %.1f / %.0f",
                        loopMs, maxLoopMs, 1000.0 / Math.max(loopMs, 0.001));
                telemetry.addData("Battery V now / at start", "%.2f / %.2f",
                        ControlHub_VoltageSensor.getVoltage(), curr_vol);
                telemetry.addData("power_adj (fixed at start)", "%.2f", power_adj);
                telemetry.addData("Runtime s", "%.1f", getRuntime());

                telemetry.addLine("=== LAST EVENTS ===");
                telemetry.addData("Last action", "%s (%.1fs ago)", lastAction, getRuntime() - lastActionAt);
                telemetry.addData("Aim ok / tries / last ok", "%d / %d / %b", aimSuccesses, aimAttempts, lastAimSuccess);
                telemetry.addData("Last A-shot dist / rpm cmd", "%.2f / %.0f", lastShotDist, lastShotRpm);
                telemetry.addData("Shots fired (A + R trigger)", "%d", shotCount);

                long depolLeft = (depolStart == 0) ? 0
                        : Math.max(0, DEPOL_SPINUP_TIME - (nowMs - depolStart));
                telemetry.addLine("=== FLAGS ===");
                telemetry.addData("shoot_toggle / RB held", "%b / %b", shoot_toggle, gamepad1.right_bumper);
                telemetry.addData("shootState / zeroState", "%d / %d", shootState, manualZeroState);
                telemetry.addData("gate_zeroed / zero timer ms", "%b / %.0f", gate_zeroed, zeroGateTimer.milliseconds());
                telemetry.addData("automatedDrive / follower busy", "%b / %b", automatedDrive, follower.isBusy());
                telemetry.addData("depol ms left", "%d", depolLeft);
                telemetry.addData("abort (Start+Back)", "%b", abort);

                Pose pose = follower.pose();
                telemetry.addLine("=== DRIVE ===");
                telemetry.addData("Pose x / y", "%.2f / %.2f", pose.x(), pose.y());
                telemetry.addData("Heading deg / rad", "%.1f / %.3f", Math.toDegrees(pose.heading()), pose.heading());
                telemetry.addData("Sticks LX / LY / RX", "%.2f / %.2f / %.2f",
                        gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
                telemetry.addData("Cmd fwd / strafe / turn", "%.2f / %.2f / %.2f",
                        -gamepad1.left_stick_y, -gamepad1.left_stick_x * 1.2, -gamepad1.right_stick_x);
                telemetry.addData("Pwr FL/FR/BL/BR", "%.2f / %.2f / %.2f / %.2f",
                        FrontLeft.getPower(), FrontRight.getPower(), BackLeft.getPower(), BackRight.getPower());
                telemetry.addData("Pos FL/FR/BL/BR", "%d / %d / %d / %d",
                        FrontLeft.getCurrentPosition(), FrontRight.getCurrentPosition(),
                        BackLeft.getCurrentPosition(), BackRight.getCurrentPosition());

                double shootTps = Shoot.getVelocity();
                double nearTps = ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE);
                telemetry.addLine("=== SHOOTER ===");
                telemetry.addData("Vel tps / rpm", "%.0f / %.0f", shootTps, ftc_fns.convert_tps_to_rpm(shootTps));
                telemetry.addData("Base rpm near / far", "%.0f / %.0f",
                        ftc_fns.near_shot_shooter_rpm, ftc_fns.far_shot_shooter_rpm);
                telemetry.addData("Scale", "%.2f", SHOOTER_SCALE);
                telemetry.addData("Near target tps / % of target", "%.0f / %.1f%%", nearTps, 100.0 * shootTps / nearTps);
                telemetry.addData("Spin-down threshold tps (80%)", "%.0f", nearTps * 0.8);
                telemetry.addData("Pwr / mode / dir", "%.2f / %s / %s", Shoot.getPower(), Shoot.getMode(), Shoot.getDirection());

                telemetry.addLine("=== INTAKE ===");
                telemetry.addData("Pwr / vel / dir", "%.2f / %.0f / %s",
                        Intake.getPower(), intakeEx.getVelocity(), Intake.getDirection());
                telemetry.addData("Triggers L(spit) / R(shoot)", "%.2f / %.2f", gamepad1.left_trigger, gamepad1.right_trigger);

                int gatePos = Gate.getCurrentPosition();
                int gateTgt = Gate.getTargetPosition();
                telemetry.addLine("=== GATE ===");
                telemetry.addData("Pos / target / error", "%d / %d / %d", gatePos, gateTgt, gateTgt - gatePos);
                telemetry.addData("Pwr / mode / dir / busy", "%.2f / %s / %s / %b",
                        Gate.getPower(), Gate.getMode(), Gate.getDirection(), Gate.isBusy());
                telemetry.addData("gate open (pos>100)", "%b", gatePos > 100);
                telemetry.addData("gate_up_position / move pwr", "%d / %.2f",
                        ftc_fns.gate_up_position, ftc_fns.gate_move_power);

                telemetry.addData("Depollinator pos", "%.2f", depollinator.getPosition());

                telemetry.addLine("=== LIMELIGHT ===");
                LLResult llr = lime.getLatestResult();
                telemetry.addData("Pipeline", Map.of(
                        1, "red_near",
                        2, "blue_near",
                        3,"red_far",
                        4,"blue_far"
                ).get(pipeline));
                telemetry.addData("Pipeline #:",pipeline);
                if (llr == null) {
                    telemetry.addData("Result", "null");
                } else {
                    telemetry.addData("Valid", llr.isValid());
                    telemetry.addData("tx / ty / ta", "%.2f / %.2f / %.3f", llr.getTx(), llr.getTy(), llr.getTa());
                    telemetry.addData("is_near_2 would say (ta > 0.6)", llr.getTa() > 0.6 ? "NEAR" : "FAR");
                }
                double limeDist = lime.getDistance();
                telemetry.addData("Distance", "%.2f", limeDist);
                telemetry.addData("Predicted A-shot rpm", limeDist > 0.5
                        ? String.format("%.0f", ftc_fns.near_shot_shooter_rpm * 0.7 * limeDist / Math.sqrt(Math.max(limeDist - 0.5, 0.25)) * SHOOTER_SCALE)
                        : "n/a (dist <= 0.5)");

                telemetry.addLine("=== BUTTONS ===");
                telemetry.addData("A B X Y", "%b %b %b %b", gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
                telemetry.addData("LB RB Back", "%b %b %b", gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.back);
                telemetry.addData("Dpad U D L R", "%b %b %b %b",
                        gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
                telemetry.update();
            }

            follower.update();

            if (gamepad1.yWasPressed()) {
                depollinator.setPosition(0.5);
                depolStart = System.currentTimeMillis();
                mark("Y depollinator pulse");
            }
            if (depolStart != 0 && (System.currentTimeMillis() - depolStart) > DEPOL_SPINUP_TIME) {
                depollinator.setPosition(0.1);
                depolStart = 0;
            }

            if (!gate_zeroed) {
                if (zeroGateTimer.milliseconds() >= 1500) {
                    ftc_fns.zero_gate(Gate);

                    gate_zeroed = true;
                    mark("auto gate zero");
                }
            }

            if (!automatedDrive) {
                follower.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x * 1.2,
                        -gamepad1.right_stick_x
                );
            }

            if (gamepad1.dpad_left) {
                Pose currentPose = follower.pose();
                follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
                mark("dpad-left heading rezero");
            }

            spitout_trigger = gamepad1.left_trigger;
            shoot_trigger = gamepad1.right_trigger;

            boolean shootHeld = shoot_trigger > TRIGGER_DEADBAND;
            if (shootState == 0 && shootHeld && !shootTriggerPrev && manualZeroState == 0) {
                mark("R-trigger manual shot");
                shotCount++;
                Intake.setPower(0);
                ftc_fns.lift_gate(false, Gate, Intake);
                shootTimer.reset();
                shootState = 1;
            } else if (shootState == 1) {
                if (ftc_fns.gate_at_open(Gate) || shootTimer.milliseconds() >= GATE_OPEN_TIMEOUT_MS) {
                    Intake.setPower(ftc_fns.shoot_trigger_intake_pwr);
                    shootTimer.reset();
                    shootState = 2;
                }
            } else if (shootState == 2 && shootTimer.milliseconds() >= SHOOT_FEED_MS) {
                Intake.setPower(0);
                shootTimer.reset();
                shootState = 3;
            } else if (shootState == 3 && shootTimer.milliseconds() >= SHOOT_SETTLE_MS) {
                ftc_fns.close_gate(Gate);
                shootState = 0;
            }
            shootTriggerPrev = shootHeld;

            if (shootState == 0) {
                boolean gateOpen = Gate.getCurrentPosition() > 100;
                boolean intakeHeld = gamepad1.right_bumper && !gateOpen && manualZeroState == 0;
                double desired;
                if (spitout_trigger > TRIGGER_DEADBAND) {
                    desired = -spitout_trigger;
                    if (!intakeHeldPrev) { }
                } else if (intakeHeld) {
                    desired = ftc_fns.ball_pickup_intake_pwr * power_adj;
                } else {
                    desired = INTAKE_IDLE_POWER;
                }
                if (Math.abs(Intake.getPower() - desired) > 0.001) {
                    Intake.setPower(desired);
                }
                if (intakeHeld && !intakeHeldPrev) mark("RB intake HOLD");
                if (!intakeHeld && intakeHeldPrev) mark("RB intake released");
                intakeHeldPrev = intakeHeld;
            }

            if (gamepad1.leftBumperWasPressed()) {
                shoot_toggle = ! shoot_toggle;
                if (Shoot.getVelocity() > ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE * 0.8)
                ) {
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                    shoot_toggle = false;
                }
                if (shoot_toggle) {
                    ftc_fns.set_shooter_speed(
                            ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE, true, Shoot, telemetry, gamepad1);
                } else {
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                }
                mark("LB shooter " + (shoot_toggle ? "ON" : "OFF"));
            }

            if (gamepad1.xWasPressed() && manualZeroState == 0 && shootState == 0) {
                mark("X gate re-zero");
                Gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                Gate.setDirection(DcMotor.Direction.FORWARD);
                Gate.setPower(ftc_fns.init_gate_lift_pwr * power_adj);
                Intake.setPower(0);
                manualZeroTimer.reset();
                manualZeroState = 1;
            } else if (manualZeroState == 1) {
                double t = manualZeroTimer.milliseconds();
                boolean stalled = t > MANUAL_ZERO_STALL_MS && Math.abs(gateEx.getVelocity()) < 10;
                boolean overTravel = Gate.getCurrentPosition() < -(int) (ftc_fns.gate_up_position * MANUAL_ZERO_MAX_TRAVEL);
                boolean timedOut = t >= MANUAL_ZERO_MS;
                if (stalled || overTravel || timedOut) {
                    ftc_fns.zero_gate(Gate);
                    ftc_fns.close_gate(Gate);
                    manualZeroState = 0;
                    mark("gate zeroed (" + (stalled ? "stall" : overTravel ? "travel limit" : "timeout") + ")");
                }
            }

            if (gamepad1.dpadDownWasPressed()) {
                ftc_fns.near_shot_shooter_rpm -= 50;
                ftc_fns.far_shot_shooter_rpm -= 50;
                mark("dpad-down rpm -50");
            } else if (gamepad1.dpadUpWasPressed()) {
                ftc_fns.near_shot_shooter_rpm += 50;
                ftc_fns.far_shot_shooter_rpm += 50;
                mark("dpad-up rpm +50");
            }

            if (gamepad1.aWasPressed() && shootState == 0 && manualZeroState == 0) {
                Intake.setPower(0);
                int near_shot = 1;

                telemetry.addData("Near Shot 1:", near_shot);

                if (Gate.getCurrentPosition()>100) {
                    ftc_fns.close_gate(Gate);
                }

                aimAttempts++;
                ftc_2025_functions.AimResultPair result_pair = ftc_fns.auto_aim(
                        false, true, FrontLeft, FrontRight, BackLeft, BackRight,
                        lime, telemetry, gamepad1);
                boolean aimed = result_pair.isSuccess();
                lastAimSuccess = aimed;

                if (abortRequested) {
                    mark("A shot cancelled by abort");
                } else if (aimed) {
                    aimSuccesses++;
                    double dist = ftc_fns.get_dist_safe(lime, true);
                    telemetry.addData("Near shot aim succeeded - distance", dist);
                    double shotRpm = ftc_fns.near_shot_shooter_rpm * 0.7 * dist / Math.sqrt(Math.max(dist - 0.5, 0.25)) * SHOOTER_SCALE;
                    shotRpm = Math.min(shotRpm, ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE * 1.5);
                    lastShotDist = dist;
                    lastShotRpm = shotRpm;
                    ftc_fns.set_shooter_speed(
                            shotRpm,
                            true, Shoot, telemetry, gamepad1);
                    ftc_fns.make_near_shot(power_adj, true, true, Intake, Gate);
                    shotCount++;
                    mark(String.format("A auto-shot @ %.2f m, %.0f rpm", dist, shotRpm));
                    Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p/4, 0, 0, ftc_fns.pidf_f/4);
                    Shoot.setPower(0.4 * SHOOTER_SCALE);
                    Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p, 0, 0, ftc_fns.pidf_f);
                } else {
                    mark("A aim FAILED");
                    hideTelemetryUntil = System.currentTimeMillis() + 5000;
                }
            }

            if (gamepad1.dpadRightWasPressed()) {
                follower.follow(parkingPath());
                automatedDrive = true;
                mark("dpad-right park path started");
            }

            if (automatedDrive && (gamepad1.backWasPressed() || !follower.isBusy())) {
                follower.manual();
                automatedDrive = false;
                mark("park path ended / cancelled");
            }
        }

        watchdog.interrupt();
    }
}
