
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "Shooter PIDF Tuning", group = "Tuning")
public class ShooterPIDFTuning extends LinearOpMode {

    // Helper class
    private final ftc_2025_functions ftc_fns =
            new ftc_2025_functions();

    // Drive motors
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // Mechanisms
    private DcMotorEx shooter;
    private DcMotor intake;
    private DcMotor gate;

    // Limelight
    private Limelight lime;

    // false = RED, true = BLUE
    private final boolean BLUE = false;

    // Battery adjustment
    private double power_adj = 1.0;

    // PIDF values
    private double P = 150;
    private double I = 0;
    private double D = 0;
    private double F = 16.8;

    // PIDF adjustment step
    private double step = 1.0;

    // Shooter status
    private double targetRPM = 0;
    private boolean shooterRunning = false;
    private boolean shooting = false;

    // Drive speed
    private static final double DRIVE_SCALE = 0.8;

    // Intake speed
    private static final double INTAKE_POWER = 1.0;

    // Four balls per shooting command
    private static final int BALL_COUNT = 4;

    // Watchdog
    private Thread watchdog;

    @Override
    public void runOpMode() {

        // =====================================
        // HARDWARE INITIALIZATION
        // =====================================

        frontLeft = hardwareMap.get(
                DcMotor.class, "LUmotor");

        frontRight = hardwareMap.get(
                DcMotor.class, "RUmotor");

        backLeft = hardwareMap.get(
                DcMotor.class, "LBmotor");

        backRight = hardwareMap.get(
                DcMotor.class, "RBmotor");

        shooter = hardwareMap.get(
                DcMotorEx.class, "outtake");

        intake = hardwareMap.get(
                DcMotor.class, "intake");

        gate = hardwareMap.get(
                DcMotor.class, "transfer");

        // Limelight
        lime = new Limelight(hardwareMap, 0);
        lime.setAlliance(2);

        // Configure motor directions and behavior
        ftc_fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                shooter,
                intake,
                gate
        );

        // Load original PIDF values
        P = ftc_fns.pidf_p;
        I = 0;
        D = 0;
        F = ftc_fns.pidf_f;

        applyPIDF();

        // Battery voltage
        VoltageSensor voltageSensor =
                hardwareMap.voltageSensor.iterator().next();

        power_adj = ftc_fns.adjust_power(
                voltageSensor.getVoltage(),
                telemetry
        );

        // Initial motor states
        intake.setPower(0);
        shooter.setVelocity(0);

        tele_red.abort = false;

        telemetry.addLine("SHOOTER PIDF TUNING");
        telemetry.addData(
                "Battery",
                "%.2f V",
                voltageSensor.getVoltage()
        );

        telemetry.addData("P", "%.2f", P);
        telemetry.addData("I", "%.2f", I);
        telemetry.addData("D", "%.2f", D);
        telemetry.addData("F", "%.2f", F);

        telemetry.addLine("Press PLAY to begin");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAllMotors();
            return;
        }

        // Start abort watchdog
        startWatchdog();

        // =====================================
        // MAIN LOOP
        // =====================================

        while (opModeIsActive()) {

            if (tele_red.abort) {
                stopAllMotors();
                break;
            }

            // ---------------------------------
            // DRIVE
            // ---------------------------------

            if (!shooting) {
                driveBotCentric();
            }

            // ---------------------------------
            // INTAKE
            // ---------------------------------

            if (!shooting) {

                // Left trigger = reverse
                if (gamepad1.left_trigger > 0.5) {
                    intake.setPower(-INTAKE_POWER);
                }

                // START = forward
                else if (gamepad1.start && !gamepad1.back) {
                    intake.setPower(INTAKE_POWER);
                }

                // Neither = stop
                else {
                    intake.setPower(0);
                }
            }

            // ---------------------------------
            // PIDF ADJUSTMENTS
            // ---------------------------------

            // RB = increase step x10
            if (gamepad1.rightBumperWasPressed()) {
                step *= 10;
            }

            // BACK = decrease step /10
            if (gamepad1.backWasPressed()) {
                step = Math.max(0.001, step / 10);
            }

            // D-pad UP
            if (gamepad1.dpadUpWasPressed()) {

                if (gamepad1.y) {
                    I += step;
                } else if (gamepad1.x) {
                    D += step;
                } else {
                    P += step;
                }
            }

            // D-pad DOWN
            if (gamepad1.dpadDownWasPressed()) {

                if (gamepad1.y) {
                    I -= step;
                } else if (gamepad1.x) {
                    D -= step;
                } else {
                    P -= step;
                }
            }

            // D-pad LEFT = decrease F
            if (gamepad1.dpadLeftWasPressed()) {
                F -= step;
            }

            // D-pad RIGHT = increase F
            if (gamepad1.dpadRightWasPressed()) {
                F += step;
            }

            // B = reset PIDF
            if (gamepad1.bWasPressed()) {
                P = 150;
                I = 0;
                D = 0;
                F = 16.8;

                applyPIDF();
            }

            // R3 = apply PIDF
            if (gamepad1.rightStickButtonWasPressed()) {
                applyPIDF();
            }

            // LB = stop shooter
            if (gamepad1.leftBumperWasPressed()) {
                shooter.setVelocity(0);
                targetRPM = 0;
                shooterRunning = false;
            }

            // ---------------------------------
            // A = AIM + SHOOT ALL FOUR BALLS
            // ---------------------------------

            if (gamepad1.aWasPressed() && !shooting) {

                shooting = true;

                intake.setPower(0);
                stopDrive();

                autoAimTestShoot();

                shooting = false;
            }

            // ---------------------------------
            // TELEMETRY
            // ---------------------------------

            double actualRPM =
                    ftc_fns.convert_tps_to_rpm(
                            shooter.getVelocity()
                    );

            telemetry.addLine("===== SHOOTER PIDF =====");

            telemetry.addData("P", "%.3f", P);
            telemetry.addData("I", "%.3f", I);
            telemetry.addData("D", "%.3f", D);
            telemetry.addData("F", "%.3f", F);

            telemetry.addData("Step", "%.4f", step);

            telemetry.addLine("------------------------");

            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Actual RPM", "%.0f", actualRPM);

            if (targetRPM > 0) {
                telemetry.addData(
                        "RPM error",
                        "%.0f",
                        targetRPM - actualRPM
                );
            }

            telemetry.addData("Shooter running", shooterRunning);
            telemetry.addData("Shooting", shooting);

            telemetry.addLine("------------------------");
            telemetry.addLine("A = AUTO AIM + SHOOT 4");
            telemetry.addLine("START = INTAKE FORWARD");
            telemetry.addLine("LEFT TRIGGER = INTAKE REVERSE");
            telemetry.addLine("R3 = APPLY PIDF");
            telemetry.addLine("LEFT STICK = DRIVE");
            telemetry.addLine("RIGHT STICK X = ROTATE");

            telemetry.update();

            idle();
        }

        if (watchdog != null) {
            watchdog.interrupt();
        }

        stopAllMotors();
    }

    // =====================================
    // APPLY PIDF
    // =====================================

    private void applyPIDF() {

        shooter.setVelocityPIDFCoefficients(
                P, I, D, F
        );

        // Synchronize helper values
        ftc_fns.pidf_p = P;
        ftc_fns.pidf_f = F;

        telemetry.addData(
                "PIDF APPLIED",
                "P %.2f I %.2f D %.2f F %.2f",
                P, I, D, F
        );

        telemetry.update();
    }

    // =====================================
    // BOT-CENTRIC MECANUM DRIVE
    // =====================================

    private void driveBotCentric() {

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        // Deadzone
        if (Math.abs(forward) < 0.05) forward = 0;
        if (Math.abs(strafe) < 0.05) strafe = 0;
        if (Math.abs(turn) < 0.05) turn = 0;

        // Mecanum wheel equations
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // Normalize
        double denominator = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        frontLeft.setPower(
                DRIVE_SCALE * fl / denominator
        );

        frontRight.setPower(
                DRIVE_SCALE * fr / denominator
        );

        backLeft.setPower(
                DRIVE_SCALE * bl / denominator
        );

        backRight.setPower(
                DRIVE_SCALE * br / denominator
        );
    }

    private void stopDrive() {

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    // =====================================
    // AUTO AIM + SHOOT FOUR BALLS
    // =====================================

    private void autoAimTestShoot() {

        if (!opModeIsActive()) return;

        intake.setPower(0);
        stopDrive();

        // Apply latest PIDF
        applyPIDF();

        // Close gate before aiming
        ftc_fns.close_gate(gate);

        telemetry.addLine("AUTO AIM STARTING");
        telemetry.update();

        // Aim once
        ftc_2025_functions.AimResultPair result =
                ftc_fns.auto_aim(
                        BLUE,
                        true,
                        frontLeft,
                        frontRight,
                        backLeft,
                        backRight,
                        lime,
                        telemetry,
                        gamepad1
                );

        if (!result.isSuccess()
                || tele_red.abort
                || !opModeIsActive()) {

            intake.setPower(0);
            stopDrive();

            telemetry.addLine("AIM FAILED - NO SHOT");
            telemetry.update();

            return;
        }

        // Get distance and calculate RPM
        double dist = ftc_fns.get_dist_safe(lime, true);

        double shotRPM = ftc_fns.rpm_for_distance(dist);

        targetRPM = shotRPM;

        telemetry.addData("Aim", "SUCCESS");
        telemetry.addData("Distance", "%.3f m", dist);
        telemetry.addData("Target RPM", "%.0f", shotRPM);
        telemetry.update();

        // Apply PIDF and spin up
        applyPIDF();

        shooterRunning = true;

        ftc_fns.set_shooter_speed(
                shotRPM,
                true,
                shooter,
                telemetry,
                gamepad1
        );

        // Do not feed if aborted
        if (tele_red.abort || !opModeIsActive()) {
            intake.setPower(0);
            return;
        }

        // ---------------------------------
        // FIRE ALL FOUR BALLS
        // ---------------------------------

        for (int ball = 1; ball <= BALL_COUNT; ball++) {

            if (tele_red.abort || !opModeIsActive()) {
                intake.setPower(0);
                break;
            }

            telemetry.addData(
                    "FIRING BALL",
                    "%d / %d",
                    ball,
                    BALL_COUNT
            );

            telemetry.update();

            // One normal feed cycle per ball
            ftc_fns.make_near_shot(
                    power_adj,
                    true,
                    true,
                    intake,
                    gate
            );

            intake.setPower(0);
        }

        if (tele_red.abort) {
            telemetry.addLine("SHOOTING ABORTED");
        } else {
            telemetry.addLine("FOUR-BALL SEQUENCE COMPLETE");
        }

        telemetry.update();

        // Keep shooter in velocity mode.
    }

    // =====================================
    // START + BACK ABORT WATCHDOG
    // =====================================

    private void startWatchdog() {

        watchdog = new Thread(() -> {

            while (!Thread.currentThread().isInterrupted()
                    && !isStopRequested()) {

                if (gamepad1.start && gamepad1.back) {
                    tele_red.abort = true;
                }

                try {
                    Thread.sleep(20);
                } catch (InterruptedException e) {
                    return;
                }
            }
        });

        watchdog.start();
    }

    // =====================================
    // STOP ALL MOTORS
    // =====================================

    private void stopAllMotors() {

        if (shooter != null) {
            shooter.setVelocity(0);
        }

        if (intake != null) {
            intake.setPower(0);
        }

        if (gate != null) {
            gate.setPower(0);
        }

        if (frontLeft != null) frontLeft.setPower(0);
        if (frontRight != null) frontRight.setPower(0);
        if (backLeft != null) backLeft.setPower(0);
        if (backRight != null) backRight.setPower(0);
    }
}
