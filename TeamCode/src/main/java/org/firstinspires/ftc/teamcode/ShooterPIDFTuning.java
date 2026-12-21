package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter PIDF Tuning", group = "Tuning")
public class ShooterPIDFTuning extends LinearOpMode {
    private static final boolean BLUE = false;
    private static final double DRIVE_SCALE = 0.8;
    private static final int BALL_COUNT = 4;
    private static final long FEED_PULSE_MS = 500;
    private static final long RECOVER_TIMEOUT_MS = 1500;

    // Editable values, in menu order
    private static final String[] NAMES = {"P", "I", "D", "F", "Target RPM"};
    private static final double[] STEPS = {1, 0.1, 0.1, 0.1, 50};
    private static final int P = 0, I = 1, D = 2, F = 3, RPM = 4;
    private final double[] values = {Robot.PIDF_P, 0, 0, Robot.PIDF_F, 2200};
    private int selected = 0;
    private int tableSelected = 0;

    private Robot robot;
    private boolean spinning = false;
    private String status = "ready";

    // Spin-up results
    private final ElapsedTime spinTimer = new ElapsedTime();
    private double riseMs = -1, peakRpm = 0, averageError = 0;

    // Per-ball results
    private double lowestRpm = 0;
    private final double[] dipRpm = new double[BALL_COUNT];
    private final double[] recoveryMs = new double[BALL_COUNT];

    private final ElapsedTime telemetryTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new Robot(this, BLUE);
        telemetry.setMsTransmissionInterval(50);
        applyPIDF();

        telemetry.addData("Battery", "%.2f V", robot.startVoltage);
        telemetry.addLine("Press PLAY. The gate will home.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.homeGate();
        robot.onWait = this::sample;   // keeps measuring during aiming and firing
        Thread watchdog = startWatchdog();

        while (opModeIsActive()) {
            if (Robot.abort) {
                stopAll();
                status = "ABORTED";
                if (!gamepad1.start && !gamepad1.back) Robot.abort = false;
            } else {
                handleMenu();
                handleActions();
                drive();
                robot.holdGate();
            }
            sample();
        }

        watchdog.interrupt();
        stopAll();
        robot.gate.setPower(0);
    }

    // ---- Controls ----
    private void handleMenu() {
        if (gamepad1.dpadUpWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % NAMES.length;

        int direction = gamepad1.dpadRightWasPressed() ? 1 : gamepad1.dpadLeftWasPressed() ? -1 : 0;
        if (direction != 0) {
            double multiplier = gamepad1.right_trigger > 0.5 ? 10 : gamepad1.left_bumper ? 0.1 : 1;
            values[selected] = Math.max(0, values[selected] + direction * STEPS[selected] * multiplier);
            applyPIDF();
            if (spinning) spinUp();
        }

        if (gamepad1.bWasPressed()) {
            values[P] = Robot.PIDF_P;
            values[I] = 0;
            values[D] = 0;
            values[F] = Robot.PIDF_F;
            applyPIDF();
            if (spinning) spinUp();
            status = "PIDF reset";
        }

        // Shoot table editing
        int tableDir = gamepad2.dpadUpWasPressed() ? -1 : gamepad2.dpadDownWasPressed() ? 1 : 0;
        if (tableDir != 0) {
            tableSelected = (tableSelected + tableDir + Robot.TABLE_RPM.length) % Robot.TABLE_RPM.length;
        }
        int rpmDir = gamepad2.dpadRightWasPressed() ? 1 : gamepad2.dpadLeftWasPressed() ? -1 : 0;
        if (rpmDir != 0) {
            double step = gamepad2.right_trigger > 0.5 ? 50 : gamepad2.left_bumper ? 1 : 10;
            Robot.TABLE_RPM[tableSelected] = Math.max(0, Robot.TABLE_RPM[tableSelected] + rpmDir * step);
            status = "table updated";
        }
        if (gamepad2.yWasPressed()) {
            captureTablePoint();
        }
        if (gamepad2.xWasPressed()) {
            deleteTablePoint();
        }
    }

    private void handleActions() {
        double intakePower = 0;
        if (gamepad1.left_trigger > 0.5) intakePower = -1;
        else if (gamepad1.right_bumper) intakePower = 1;
        robot.intake.setPower(intakePower);

        // Read all three so no press is left queued
        boolean toggle = gamepad1.aWasPressed();
        boolean fire = gamepad1.xWasPressed();
        boolean aimAndFire = gamepad1.yWasPressed();

        if (toggle) {
            if (spinning) {
                robot.stopShooter();
                spinning = false;
                status = "stopped";
            } else {
                spinUp();
                status = "spinning";
            }
        } else if (fire) {
            stopDrive();
            fireBalls();
        } else if (aimAndFire) {
            stopDrive();
            status = "aiming";
            if (robot.aim()) {
                double dist = robot.targetDistance();
                values[RPM] = Math.max(0, robot.rpmForDistance(dist) + Robot.SHOT_RPM_OFFSET);
                spinUp();
                fireBalls();
            } else {
                status = "aim failed";
            }
        }
    }

    private void drive() {
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);
        double scale = DRIVE_SCALE / Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));

        robot.frontLeft.setPower(scale * (forward + strafe + turn));
        robot.frontRight.setPower(scale * (forward - strafe - turn));
        robot.backLeft.setPower(scale * (forward - strafe + turn));
        robot.backRight.setPower(scale * (forward + strafe - turn));
    }

    private double deadband(double value) {
        return Math.abs(value) < 0.05 ? 0 : value;
    }

    private void stopDrive() {
        robot.frontLeft.setPower(0);
        robot.frontRight.setPower(0);
        robot.backLeft.setPower(0);
        robot.backRight.setPower(0);
    }

    // ---- Shooter ----
    private void applyPIDF() {
        robot.shooter.setVelocityPIDFCoefficients(values[P], values[I], values[D], values[F]);
    }

    private void spinUp() {
        spinning = true;
        riseMs = -1;
        peakRpm = 0;
        averageError = 0;
        spinTimer.reset();
        robot.setShooterRpm(values[RPM]);
    }

    private double actualRpm() {
        return robot.shooter.getVelocity() * 60 / Robot.TICKS_PER_REV;
    }

    private boolean belowSpeed() {
        return actualRpm() < 0.98 * values[RPM];
    }

    /** Feeds one ball at a time and records how far rpm drops and how long it takes to return. */
    private void fireBalls() {
        if (!spinning) spinUp();
        for (int ball = 0; ball < BALL_COUNT; ball++) {
            dipRpm[ball] = recoveryMs[ball] = 0;
        }

        for (int ball = 0; ball < BALL_COUNT && robot.running(); ball++) {
            status = "ball " + (ball + 1);
            robot.waitWhile(this::belowSpeed, RECOVER_TIMEOUT_MS);
            robot.openGate();
            robot.waitForGate();

            lowestRpm = actualRpm();
            ElapsedTime timer = new ElapsedTime();
            robot.intake.setPower(1);
            robot.pause(FEED_PULSE_MS);
            robot.intake.setPower(0);
            robot.closeGate();
            robot.waitWhile(this::belowSpeed, RECOVER_TIMEOUT_MS);

            dipRpm[ball] = values[RPM] - lowestRpm;
            recoveryMs[ball] = timer.milliseconds();
            robot.waitForGate();
        }
        robot.intake.setPower(0);
        status = "sequence done";
    }

    private void captureTablePoint() {
        double dist = robot.targetDistance();
        if (dist < 0.5) {
            status = "no target for table";
            return;
        }
        double rpm = values[RPM];
        int insertAt = Robot.TABLE_DIST_M.length;
        for (int i = 0; i < Robot.TABLE_DIST_M.length; i++) {
            if (Math.abs(Robot.TABLE_DIST_M[i] - dist) < 0.05) {
                Robot.TABLE_RPM[i] = rpm;
                tableSelected = i;
                status = String.format("table[%d] = %.0f rpm @ %.2fm", i, rpm, Robot.TABLE_DIST_M[i]);
                return;
            }
            if (dist < Robot.TABLE_DIST_M[i]) {
                insertAt = i;
                break;
            }
        }
        Robot.TABLE_DIST_M = insertAt(Robot.TABLE_DIST_M, insertAt, dist);
        Robot.TABLE_RPM = insertAt(Robot.TABLE_RPM, insertAt, rpm);
        tableSelected = insertAt;
        status = String.format("added table point %.2fm -> %.0f", dist, rpm);
    }

    private void deleteTablePoint() {
        if (Robot.TABLE_DIST_M.length <= 1) {
            status = "can't delete last point";
            return;
        }
        Robot.TABLE_DIST_M = removeAt(Robot.TABLE_DIST_M, tableSelected);
        Robot.TABLE_RPM = removeAt(Robot.TABLE_RPM, tableSelected);
        if (tableSelected >= Robot.TABLE_DIST_M.length) tableSelected = Robot.TABLE_DIST_M.length - 1;
        status = "deleted table point";
    }

    private static double[] insertAt(double[] arr, int index, double value) {
        double[] out = new double[arr.length + 1];
        System.arraycopy(arr, 0, out, 0, index);
        out[index] = value;
        System.arraycopy(arr, index, out, index + 1, arr.length - index);
        return out;
    }

    private static double[] removeAt(double[] arr, int index) {
        double[] out = new double[arr.length - 1];
        System.arraycopy(arr, 0, out, 0, index);
        System.arraycopy(arr, index + 1, out, index, arr.length - index - 1);
        return out;
    }

    // ---- Measuring and telemetry ----
    private void sample() {
        double rpm = actualRpm();
        lowestRpm = Math.min(lowestRpm, rpm);

        if (spinning) {
            peakRpm = Math.max(peakRpm, rpm);
            if (riseMs < 0 && rpm >= 0.95 * values[RPM]) riseMs = spinTimer.milliseconds();
            if (riseMs >= 0) averageError = 0.98 * averageError + 0.02 * Math.abs(values[RPM] - rpm);
        }
        if (telemetryTimer.milliseconds() >= 100) {
            telemetryTimer.reset();
            showTelemetry(rpm);
        }
    }

    private void showTelemetry(double rpm) {
        telemetry.addData("Status", status);
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == selected ? "> " : "  ") + NAMES[i], "%.2f", values[i]);
        }
        telemetry.addData("Actual RPM", "%.0f (error %.0f)", rpm, spinning ? values[RPM] - rpm : 0);
        telemetry.addData("Rise to 95%", riseMs < 0 ? "-" : String.format("%.0f ms", riseMs));
        telemetry.addData("Overshoot", "%.0f rpm", Math.max(0, peakRpm - values[RPM]));
        telemetry.addData("Average error", "%.0f rpm", averageError);
        for (int i = 0; i < BALL_COUNT; i++) {
            telemetry.addData("Ball " + (i + 1), "dip %.0f rpm, %.0f ms", dipRpm[i], recoveryMs[i]);
        }
        telemetry.addLine("--- Shoot table (gamepad2) ---");
        telemetry.addData("Distance now", "%.2f m", robot.targetDistance());
        telemetry.addData("Table RPM for dist", "%.0f", robot.rpmForDistance(robot.targetDistance()));
        for (int i = 0; i < Robot.TABLE_DIST_M.length; i++) {
            telemetry.addData((i == tableSelected ? ">*" : "  ") + String.format("%.2fm", Robot.TABLE_DIST_M[i]),
                    "%.0f rpm", Robot.TABLE_RPM[i]);
        }
        telemetry.addLine("GP1 Dpad pick/tune PIDF (RT x10, LB x0.1) | A spin X fire Y aim+fire B reset");
        telemetry.addLine("GP2 Dpad pick row, L/R tune rpm (RT x50, LB x1) | Y capture @dist | X delete");
        telemetry.addLine("RB intake | LT reverse | Start+Back stop");
        telemetry.update();
    }

    // ---- Safety ----
    private void stopAll() {
        stopDrive();
        robot.stopShooter();
        robot.intake.setPower(0);
        spinning = false;
    }

    private Thread startWatchdog() {
        Thread watchdog = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !isStopRequested()) {
                if (gamepad1.start && gamepad1.back) Robot.abort = true;
                try { Thread.sleep(20); } catch (InterruptedException e) { return; }
            }
        });
        watchdog.start();
        return watchdog;
    }
}