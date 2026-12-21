package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Arrays;

public abstract class TeleBase extends LinearOpMode {
    static final double DEADBAND = 0.05;
    static final double STICK_SIGN = -1;
    static final double HOLD_SETTLE_MS = 250;
    static final long CHORD_WINDOW_MS = 80;
    static final long TELEMETRY_MS = 200;
    static final double PRESPIN_SCALE = 0.85;
    static final int X = 0, Y = 1, A = 2, B = 3;

    public static Pose startPose;

    protected abstract boolean isBlue();

    private Robot robot;
    private Follower follower;
    private boolean blue;

    private boolean shooterOn, gateOpen, depollinatorOut, triggerWasHeld;
    private boolean fieldCentric, reversed, holding;
    private boolean positionHold = true;
    private double fieldForward;
    private double prespinRpm = 2500;
    private final ElapsedTime stickIdle = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    private final long[] pending = {-1, -1, -1, -1};
    private boolean chordLatched;
    private String lastAction = "none";

    @Override
    public void runOpMode() {
        blue = isBlue();
        robot = new Robot(this, blue);
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        follower = Constants.create(hardwareMap);   // after Robot so Pedro's motor directions apply
        follower.setPose(startPose != null ? startPose : PoseFactory.radians().of(120.5, 131.685, 0));
        follower.update();

        telemetry.addData("Alliance", blue ? "BLUE" : "RED");
        telemetry.addData("Battery", "%.2f V", robot.startVoltage);
        telemetry.update();
        waitForStart();

        robot.homeGate();
        robot.idleShooter();
        follower.update();
        fieldForward = follower.pose().heading();
        Thread watchdog = startWatchdog();

        while (opModeIsActive()) {
            if (Robot.abort) {
                reset();
                continue;
            }
            follower.update();
            handleButtons();
            drive();
            handleMechanisms();
            showTelemetry();
        }
        watchdog.interrupt();
    }

    /** Start+Back aborts, even while the main loop is blocked. */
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

    private void reset() {
        follower.manual();
        robot.frontLeft.setPower(0);
        robot.frontRight.setPower(0);
        robot.backLeft.setPower(0);
        robot.backRight.setPower(0);
        robot.stopShooter();
        robot.intake.setPower(0);
        robot.setDepollinator(false);
        robot.closeGate();
        shooterOn = gateOpen = depollinatorOut = triggerWasHeld = holding = false;
        Robot.abort = false;
        lastAction = "abort: soft reset";
    }

    // ---- Buttons ----
    private void handleButtons() {
        long now = System.currentTimeMillis();
        boolean[] pressed = {gamepad1.xWasPressed(), gamepad1.yWasPressed(),
                gamepad1.aWasPressed(), gamepad1.bWasPressed()};
        for (int i = 0; i < 4; i++) {
            if (pressed[i]) pending[i] = now;
        }

        // X+Y+A+B together toggles field-centric
        if (gamepad1.x && gamepad1.y && gamepad1.a && gamepad1.b && !chordLatched) {
            chordLatched = true;
            fieldCentric = !fieldCentric;
            if (fieldCentric) {
                fieldForward = follower.pose().heading();
                reversed = false;
            }
            lastAction = fieldCentric ? "field-centric" : "robot-centric";
        }
        if (chordLatched) Arrays.fill(pending, -1);
        if (!gamepad1.x && !gamepad1.y && !gamepad1.a && !gamepad1.b) chordLatched = false;

        if (ready(B, now)) {
            blue = !blue;
            robot.limelight.setAlliance(blue ? 1 : 2);
            lastAction = blue ? "alliance blue" : "alliance red";
        }
        if (gamepad1.leftStickButtonWasPressed()) reversed = !reversed;
        if (gamepad1.dpadLeftWasPressed()) positionHold = !positionHold;
    }

    /** True once a face button press has outlasted the chord window. */
    private boolean ready(int button, long now) {
        if (pending[button] < 0 || now - pending[button] < CHORD_WINDOW_MS) return false;
        pending[button] = -1;
        return true;
    }

    // ---- Drive ----
    private void drive() {
        boolean sticks = Math.abs(gamepad1.left_stick_x) > DEADBAND
                || Math.abs(gamepad1.left_stick_y) > DEADBAND
                || Math.abs(gamepad1.right_stick_x) > DEADBAND;
        if (sticks || !positionHold) {
            stickIdle.reset();
            holding = false;
        }
        if (holding) return;

        if (positionHold && !sticks && stickIdle.milliseconds() >= HOLD_SETTLE_MS) {
            follower.hold(follower.pose());
            holding = true;
            return;
        }
        double heading = fieldCentric
                ? follower.pose().heading() - fieldForward + (reversed ? Math.PI : 0) : 0;
        follower.manual(ManualDrive.fieldCentric(
                STICK_SIGN * gamepad1.left_stick_y,
                STICK_SIGN * gamepad1.left_stick_x,
                STICK_SIGN * gamepad1.right_stick_x,
                heading));
        follower.update();
    }

    private void releaseHold() {
        holding = false;
        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
        stickIdle.reset();
    }

    // ---- Mechanisms: button presses are mapped here ----
    private void handleMechanisms() {
        long now = System.currentTimeMillis();
        boolean triggerHeld = gamepad1.right_trigger > DEADBAND;

        if (triggerHeld && !triggerWasHeld) toggleGate();
        if (ready(X, now)) homeGate();
        if (ready(Y, now)) toggleDepollinator();
        if (ready(A, now)) autoShoot();
        if (gamepad1.leftBumperWasPressed()) toggleShooter();
        if (gamepad1.dpadRightWasPressed()) spitShooter();

        if (gamepad1.dpadUpWasPressed()) trimRpm(50);
        else if (gamepad1.dpadDownWasPressed()) trimRpm(-50);

        triggerWasHeld = triggerHeld;

        // Run every loop
        robot.holdGate();
        runIntake();
        updateShooterBoost();
    }

    // ---- Gate ----
    private void toggleGate() {
        gateOpen = !gateOpen;
        if (gateOpen) robot.openGate();
        else robot.closeGate();
        lastAction = gateOpen ? "gate open" : "gate closed";
    }

    private void homeGate() {
        releaseHold();   // stop driving while this blocks
        robot.homeGate();
        gateOpen = depollinatorOut = false;
        lastAction = "gate homed";
    }

    // ---- Intake: left trigger spits out, right bumper intakes/feeds ----
    private void runIntake() {
        double power = 0;
        if (gamepad1.left_trigger > DEADBAND) power = -gamepad1.left_trigger;
        else if (gamepad1.right_bumper) power = robot.powerAdjust;
        robot.intake.setPower(power);
    }

    // ---- Depollinator ----
    private void toggleDepollinator() {
        depollinatorOut = !depollinatorOut;
        robot.setDepollinator(depollinatorOut);
        lastAction = "depollinator";
    }

    // ---- Shooter ----
    private double prespinTarget() {
        return prespinRpm * PRESPIN_SCALE;
    }

    private void toggleShooter() {
        boolean spinning = robot.shooter.getVelocity() > Robot.rpmToTps(prespinTarget() * 0.8);
        shooterOn = !shooterOn && !spinning;
        robot.setShooterRpm(shooterOn ? prespinTarget() : Robot.IDLE_RPM);
        lastAction = shooterOn ? "shooter on" : "shooter off";
    }

    private void updateShooterBoost() {
        if (shooterOn && gateOpen) {
            robot.updateBoost(prespinTarget());
            return;
        }
        if (shooterOn && robot.isBoosted()) robot.setShooterRpm(prespinTarget());
        robot.resetBoost();
    }

    private void trimRpm(int delta) {
        prespinRpm += delta;
        robot.rpmTrim += delta;
        lastAction = "rpm trim " + delta;
    }

    private void spitShooter() {
        releaseHold();
        robot.reverseShooter(0.8, 0, 2000);
        shooterOn = false;
        robot.idleShooter();
    }

    private void autoShoot() {
        releaseHold();
        robot.intake.setPower(0);
        robot.closeGate();
        gateOpen = false;

        if (!robot.aim()) {
            lastAction = "aim failed";
        } else {
            double dist = robot.targetDistance();
            double rpm = robot.shoot(dist);
            shooterOn = false;
            lastAction = String.format("shot @ %.2f m, %.0f rpm", dist, rpm);
        }
        stickIdle.reset();
    }

    private void showTelemetry() {
        if (telemetryTimer.milliseconds() < TELEMETRY_MS) return;
        telemetryTimer.reset();
        Pose pose = follower.pose();
        telemetry.addData("Last action", lastAction);
        telemetry.addData("Alliance", blue ? "blue" : "red");
        telemetry.addData("Drive", "%s%s, hold %b", fieldCentric ? "field" : "robot",
                reversed ? " (reversed)" : "", positionHold);
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter rpm / pre-spin", "%.0f / %.0f",
                robot.shooter.getVelocity() * 60 / Robot.TICKS_PER_REV, prespinTarget());
        telemetry.addData("Gate pos / target", "%d / %d",
                robot.gate.getCurrentPosition(), robot.gate.getTargetPosition());
        telemetry.addData("Tags / distance", "%d / %.2f m",
                robot.limelight.getTagCount(), robot.limelight.getDistance());
        telemetry.addData("Battery at start", "%.2f V", robot.startVoltage);
        telemetry.update();
    }
}
