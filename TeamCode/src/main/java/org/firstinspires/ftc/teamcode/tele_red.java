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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.api.Paths.*;

import java.util.Arrays;
import java.util.List;


@TeleOp(name = "2025-retrofit", group = "TeleOp")
public class tele_red extends LinearOpMode {
    ftc_2025_functions ftc_fns = new ftc_2025_functions();
    private ElapsedTime zeroGateTimer = new ElapsedTime();

    // Private variables
    double shoot_trigger = 0;
    double spitout_trigger = 0;
    boolean intake_toggle = false;
    boolean shoot_toggle = false;
    boolean gate_zeroed = false;

    // Pedro pathing
    private Follower follower;
    private  final PoseFactory p = PoseFactory.radians();
    public static Pose startPose;
    private boolean automatedDrive;
    private long depolStart=0;
    static final long DEPOL_SPINUP_TIME=3000;
    private boolean depollinate = false;

    // ---- Telemetry bookkeeping ----
    private ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0, maxLoopMs = 0;
    private int loopCount = 0;
    private long hideTelemetryUntil = 0;   // while now < this, skip our telemetry so auto_aim's own lines stay visible
    private String lastAction = "none";
    private double lastActionAt = 0;
    private int aimAttempts = 0, aimSuccesses = 0, shotCount = 0;
    private boolean lastAimSuccess = false;
    private double lastShotDist = 0, lastShotRpm = 0;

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
        // Define Devices
        DcMotor FrontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor FrontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor BackLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor BackRight = hardwareMap.get(DcMotor.class, "RBmotor");
        DcMotorEx Shoot = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotor Intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor Gate = hardwareMap.get(DcMotor.class, "transfer");
        Servo depollinator= hardwareMap.get(Servo.class, "depop");
        VoltageSensor ControlHub_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        lime = new Limelight( hardwareMap, 6) ;

        // Extended views of the same motors (for current draw, tolerance, velocity)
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

        // Set up telemetry
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        // Fewer hub reads per loop
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // adjust power based on voltage
        double curr_vol = ControlHub_VoltageSensor.getVoltage();
        double power_adj = ftc_fns.adjust_power(curr_vol, telemetry);

        follower = Constants.create(hardwareMap);
        follower.setPose(
                startPose == null ? p.of(120.5, 131.685, Math.toRadians(0)) : startPose);
        follower.update();
        waitForStart();

        // Initial gate zeroing (in case auton stopped at a point where gate is down)
        // NOTE: with these three lines commented out, zeroGateTimer has been running since the
        // OpMode object was created, so zero_gate() fires on the very first loop pass and
        // whatever position the gate is in at Play becomes zero.
        //Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //Gate.setPower(ftc_fns.init_gate_lift_pwr * power_adj);
        //zeroGateTimer.reset();
        follower.manual();
        loopTimer.reset();
        while (opModeIsActive()) {
            // ====================== TELEMETRY ======================
            loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopCount++ > 5) maxLoopMs = Math.max(maxLoopMs, loopMs); // skip startup loops

            if (System.currentTimeMillis() >= hideTelemetryUntil) {
                // ===== SYSTEM =====
                telemetry.addLine("=== SYSTEM ===");
                telemetry.addData("Loop ms / max / Hz", "%.1f / %.1f / %.0f",
                        loopMs, maxLoopMs, 1000.0 / Math.max(loopMs, 0.001));
                telemetry.addData("Battery V now / at start", "%.2f / %.2f",
                        ControlHub_VoltageSensor.getVoltage(), curr_vol);
                telemetry.addData("power_adj (fixed at start)", "%.2f", power_adj);
                telemetry.addData("Runtime s", "%.1f", getRuntime());

                // ===== LAST EVENTS =====
                telemetry.addLine("=== LAST EVENTS ===");
                telemetry.addData("Last action", "%s (%.1fs ago)", lastAction, getRuntime() - lastActionAt);
                telemetry.addData("Aim ok / tries / last ok", "%d / %d / %b", aimSuccesses, aimAttempts, lastAimSuccess);
                telemetry.addData("Last A-shot dist / rpm cmd", "%.2f / %.0f", lastShotDist, lastShotRpm);
                telemetry.addData("Shots fired (A + R trigger)", "%d", shotCount);

                // ===== FLAGS =====
                long depolLeft = (depolStart == 0) ? 0
                        : Math.max(0, DEPOL_SPINUP_TIME - (System.currentTimeMillis() - depolStart));
                telemetry.addLine("=== FLAGS ===");
                telemetry.addData("shoot_toggle / intake_toggle", "%b / %b", shoot_toggle, intake_toggle);
                telemetry.addData("gate_zeroed / zero timer ms", "%b / %.0f", gate_zeroed, zeroGateTimer.milliseconds());
                telemetry.addData("automatedDrive / follower busy", "%b / %b", automatedDrive, follower.isBusy());
                telemetry.addData("depollinate / depol ms left", "%b / %d", depollinate, depolLeft);

                // ===== DRIVE / POSE =====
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
                telemetry.addData("Dir FL/FR/BL/BR", "%s %s %s %s",
                        FrontLeft.getDirection(), FrontRight.getDirection(),
                        BackLeft.getDirection(), BackRight.getDirection());

                // ===== SHOOTER =====
                double shootTps = Shoot.getVelocity();
                double nearTps = ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm);
                PIDFCoefficients pidf = Shoot.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                telemetry.addLine("=== SHOOTER ===");
                telemetry.addData("Vel tps / rpm", "%.0f / %.0f", shootTps, ftc_fns.convert_tps_to_rpm(shootTps));
                telemetry.addData("Base rpm near / far", "%.0f / %.0f",
                        ftc_fns.near_shot_shooter_rpm, ftc_fns.far_shot_shooter_rpm);
                telemetry.addData("Near target tps / % of target", "%.0f / %.1f%%", nearTps, 100.0 * shootTps / nearTps);
                telemetry.addData("Spin-down threshold tps (80%)", "%.0f", nearTps * 0.8);
                telemetry.addData("Pwr / mode / dir", "%.2f / %s / %s", Shoot.getPower(), Shoot.getMode(), Shoot.getDirection());
                telemetry.addData("PIDF P/I/D/F", "%.1f / %.1f / %.1f / %.2f", pidf.p, pidf.i, pidf.d, pidf.f);
                telemetry.addData("Current A / over", "%.2f / %b", Shoot.getCurrent(CurrentUnit.AMPS), Shoot.isOverCurrent());

                // ===== INTAKE =====
                telemetry.addLine("=== INTAKE ===");
                telemetry.addData("Pwr / vel / dir", "%.2f / %.0f / %s",
                        Intake.getPower(), intakeEx.getVelocity(), Intake.getDirection());
                telemetry.addData("Current A / over", "%.2f / %b", intakeEx.getCurrent(CurrentUnit.AMPS), intakeEx.isOverCurrent());
                telemetry.addData("Triggers L(spit) / R(shoot)", "%.2f / %.2f", gamepad1.left_trigger, gamepad1.right_trigger);

                // ===== GATE =====
                int gatePos = Gate.getCurrentPosition();
                int gateTgt = Gate.getTargetPosition();
                telemetry.addLine("=== GATE ===");
                telemetry.addData("Pos / target / error", "%d / %d / %d", gatePos, gateTgt, gateTgt - gatePos);
                telemetry.addData("Pwr / mode / dir / busy", "%.2f / %s / %s / %b",
                        Gate.getPower(), Gate.getMode(), Gate.getDirection(), Gate.isBusy());
                telemetry.addData("Tolerance ticks", "%d", gateEx.getTargetPositionTolerance());
                telemetry.addData("Current A / over", "%.2f / %b", gateEx.getCurrent(CurrentUnit.AMPS), gateEx.isOverCurrent());
                telemetry.addData("pos>100 (bumper/A checks) / pos>50 (trigger)", "%b / %b", gatePos > 100, gatePos > 50);
                telemetry.addData("gate_up_position / init lift pwr", "%d / %.2f",
                        ftc_fns.gate_up_position, ftc_fns.init_gate_lift_pwr);

                // ===== DEPOLLINATOR =====
                telemetry.addData("Depollinator pos", "%.2f", depollinator.getPosition());

                // ===== LIMELIGHT =====
                telemetry.addLine("=== LIMELIGHT ===");
                LLResult llr = lime.getLatestResult();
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
                        ? String.format("%.0f", ftc_fns.near_shot_shooter_rpm * 0.7 * limeDist / Math.sqrt(limeDist - 0.5))
                        : "n/a (dist <= 0.5)");

                // ===== BUTTONS (raw states only - WasPressed() would eat the edge) =====
                telemetry.addLine("=== BUTTONS ===");
                telemetry.addData("A B X Y", "%b %b %b %b", gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
                telemetry.addData("LB RB Back", "%b %b %b", gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.back);
                telemetry.addData("Dpad U D L R", "%b %b %b %b",
                        gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
                telemetry.update();
            }
            // ==================== END TELEMETRY ====================

            follower.update();
            if(gamepad1.yWasPressed()){
                depollinate=!depollinate;
            }
            if(depollinate){
                depollinator.setPosition(0.5);
                depolStart = System.currentTimeMillis();
                depollinate=false;
                mark("Y depollinator pulse");
            }

            if((System.currentTimeMillis()-depolStart)>DEPOL_SPINUP_TIME){
                depollinator.setPosition(0.1);
                depolStart=0;
            }

            // Initial gate zeroing (in case auton stopped at a point where gate is down)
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
                        -gamepad1.left_stick_x * 1.2, // Strafe correction
                        -gamepad1.right_stick_x

                );
            }

            if (gamepad1.dpad_left) { // rezero heading for field centric driving
                Pose currentPose = follower.pose();
                // Set current position to current X/Y but 0 Rotation
                follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
                mark("dpad-left heading rezero");
            }

            // Intake motion
            spitout_trigger = gamepad1.left_trigger;
            shoot_trigger = gamepad1.right_trigger;

            // Left trigger to backspin intake
            if (spitout_trigger > 0) {
                mark("L-trigger spit");
                Intake.setPower(-spitout_trigger);
                sleep(100);
                Intake.setPower(0);
            }

            // right trigger to manually shoot when aiming doesn't work
            if (shoot_trigger > 0) {
                mark("R-trigger manual shot");
                shotCount++;
                if (Gate.getCurrentPosition() > 50) {
                    ftc_fns.lift_gate(true, Gate, Intake);
                }
                Intake.setPower(ftc_fns.shoot_trigger_intake_pwr);
                sleep(600);
                Intake.setPower(0);
                sleep(50); // wait till intake stops spinning and balls all leave
                ftc_fns.close_gate(Gate);
            }

            // Left toggle to spin up/down shooter
            if (gamepad1.leftBumperWasPressed()) {
                shoot_toggle = ! shoot_toggle;
                if (Shoot.getVelocity() > ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * 0.8)
                ) {
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                    shoot_toggle = false;
                }
                if (shoot_toggle) { // speed up shooter wheel to near shot rpm
                    ftc_fns.set_shooter_speed(
                            ftc_fns.near_shot_shooter_rpm, true, Shoot,telemetry, gamepad1);
                } else { // stop shooter wheel
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                }
                mark("LB shooter " + (shoot_toggle ? "ON" : "OFF"));
            }
            // Right toggle to spin up/down intake
            if (gamepad1.rightBumperWasPressed()) {
                intake_toggle = ! intake_toggle;
                if (Intake.getPower() < 0.3) {
                    intake_toggle = true;
                }
                if (intake_toggle) {
                    if (Gate.getCurrentPosition() > 100) {
                        // pass
                        mark("RB intake blocked (gate reads open)");
                    } else {
                        Intake.setPower(ftc_fns.ball_pickup_intake_pwr * power_adj);
                        mark("RB intake ON");
                    }
                } else {
                    Intake.setPower(0.2);
                    mark("RB intake idle 0.2");
                }
            }



            // Manually zero gate
            if (gamepad1.xWasPressed()) {
                mark("X gate re-zero");
                Gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                Gate.setDirection(DcMotor.Direction.FORWARD);
                Gate.setPower(ftc_fns.init_gate_lift_pwr * power_adj);
                sleep(1500);
                ftc_fns.zero_gate(Gate);
                ftc_fns.close_gate(Gate);
            }

            // Shooter rpm adjust (base rpm values are shown in the SHOOTER telemetry section)
            if (gamepad1.dpadDownWasPressed()) {
                ftc_fns.near_shot_shooter_rpm -= 50;
                ftc_fns.far_shot_shooter_rpm -= 50;
                mark("dpad-down rpm -50");
            } else if (gamepad1.dpadUpWasPressed()) {
                ftc_fns.near_shot_shooter_rpm += 50;
                ftc_fns.far_shot_shooter_rpm += 50;
                mark("dpad-up rpm +50");
            }

            // Shooting
            if (gamepad1.aWasPressed() ) {
                Intake.setPower(0);
                int near_shot = 1;

                telemetry.addData("Near Shot 1:", near_shot);

                if (Gate.getCurrentPosition()>100) {
                    // close gate if not already, to prevent balls from accidentally being
                    // shot out when shooter is spinning up/down
                    ftc_fns.close_gate(Gate);
                }

                aimAttempts++;
                ftc_2025_functions.AimResultPair result_pair = ftc_fns.auto_aim(
                        false, true, FrontLeft, FrontRight, BackLeft, BackRight,
                        lime, telemetry, gamepad1);
                boolean aimed = result_pair.isSuccess();
                lastAimSuccess = aimed;

                if (aimed) {
                    aimSuccesses++;
                    double dist = ftc_fns.get_dist_safe(lime, true);
                    telemetry.addData("Near shot aim succeeded - distance", dist);
                    double shotRpm = ftc_fns.near_shot_shooter_rpm * 0.7 * dist / (Math.sqrt(dist - 0.5));
                    lastShotDist = dist;
                    lastShotRpm = shotRpm;
                    ftc_fns.set_shooter_speed(
                            shotRpm,
                            true, Shoot, telemetry, gamepad1);
                    ftc_fns.make_near_shot(power_adj, true, true, Intake, Gate);
                    shotCount++;
                    mark(String.format("A auto-shot @ %.2f m, %.0f rpm", dist, shotRpm));
                    // Slow down shooter but not to 0
                    Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p/4, 0, 0, ftc_fns.pidf_f/4);
                    Shoot.setPower(0.4);
                    Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p, 0, 0, ftc_fns.pidf_f);
//                            ftc_fns.power_down_shooter(Shoot);
                } else {
                    mark("A aim FAILED");
                    // keep auto_aim()'s own fail-reason telemetry on screen for 5 s
                    hideTelemetryUntil = System.currentTimeMillis() + 5000;
                }



                // Uncomment next line to see above telemetry data. Comment out by default
                // to allow message from auto_aim() to remain on telemetry.
//                telemetry.update();
            }

            // Automated PathFollowing
            if (gamepad1.dpadRightWasPressed()) {
                follower.follow(parkingPath());
                automatedDrive = true;
                mark("dpad-right park path started");
            }

            // Stop automated following if the follower is done, or if X is pressed
            if (automatedDrive && (gamepad1.backWasPressed() || !follower.isBusy())) {
                follower.manual();
                automatedDrive = false;
                mark("park path ended / cancelled");
            }
        }
    }
}