package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

/** Hardware and mechanisms shared by TeleOp and auto. Tuned at 13.7 V. */
public class Robot {
    // Gate (0 = hard stop)
    static final int GATE_CLOSED_TICKS = 85;
    static final int GATE_OPEN_TICKS = 340;
    static final double GATE_HOME_POWER = -0.2;
    static final double GATE_MOVE_POWER = 0.7;
    static final double GATE_HOLD_POWER = 1.0;   // lower (try 0.7) if the motor gets hot
    static final long GATE_TIMEOUT_MS = 1500;

    // Shooter
    static final int TICKS_PER_REV = 28;
    static final double PIDF_P = 85, PIDF_F = 16.8;
    static final double MIN_FEED_FRACTION = 0.95;

    // Recovery boost: +4% per ball fired, up to 4 steps
    static final double BOOST_STEP = 0.04;
    static final int MAX_BOOST_STEPS = 4;
    static final double DIP_FRACTION = 0.95;
    static final double RECOVER_FRACTION = 0.98;

    // Flywheel idles at about 1/3 of shot speed
    static final double IDLE_RPM = 750;

    // Auto shot. Worst case with AIM_TIMEOUT_MS: 1500 + 800 + 250 + 2450 = 5000 ms
    static final long SPINUP_TIMEOUT_MS = 800;
    static final long GATE_OPEN_WAIT_MS = 250;
    static final long FEED_MS = 2450;
    static final double SHOT_RPM_OFFSET = -50;

    // Shot table: Limelight distance (m) -> rpm. Ascending, same length.
    static double[] TABLE_DIST_M = {1.3, 1.35, 1.45, 1.5, 1.55, 1.60};
    static double[] TABLE_RPM = {2181, 2230, 2241, 2300, 2240, 2290};
    static double TABLE_SCALE = 1.01;
    static final double MAX_RPM = 6000;

    // Auto aim
    static final double AIM_TOLERANCE_DEG = 3.5;   // keep above 3: drift is ~1-2 degrees
    static final double AIM_TURN_POWER = 0.4;
    static final double AIM_REF_DIST_M = 3.0;
    static final long AIM_TIMEOUT_MS = 1500;
    static final long AIM_READ_TIMEOUT_MS = 300;

    static final double DEPOL_IN = 0.1, DEPOL_OUT = 0.5;

    public static volatile boolean abort = false;

    public final DcMotor frontLeft, frontRight, backLeft, backRight;
    public final DcMotorEx shooter, intake, gate;
    public final Limelight limelight;
    public final double startVoltage, powerAdjust;

    /** Extra work to do while waiting (auto uses it to keep Pedro updating). */
    public Runnable onWait = () -> {};
    public double rpmTrim = 0;

    private final LinearOpMode opMode;
    private final Servo depollinator1, depollinator2;
    private boolean gateHeld = false;
    private int gateTarget = 0;
    private int boostSteps = 0;
    private boolean boostArmed = false;

    public Robot(LinearOpMode opMode, boolean isBlue) {
        this.opMode = opMode;
        abort = false;
        HardwareMap map = opMode.hardwareMap;

        frontLeft = map.get(DcMotor.class, "LUmotor");
        frontRight = map.get(DcMotor.class, "RUmotor");
        backLeft = map.get(DcMotor.class, "LBmotor");
        backRight = map.get(DcMotor.class, "RBmotor");
        shooter = map.get(DcMotorEx.class, "outtake");
        intake = map.get(DcMotorEx.class, "intake");
        gate = map.get(DcMotorEx.class, "transfer");
        depollinator1 = map.get(Servo.class, "depop");
        depollinator2 = map.get(Servo.class, "depop2");

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        gate.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight, shooter, intake}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(PIDF_P, 0, 0, PIDF_F);

        limelight = new Limelight(map);
        limelight.setAlliance(isBlue ? 1 : 2);

        startVoltage = map.get(VoltageSensor.class, "Control Hub").getVoltage();
        powerAdjust = startVoltage >= 13 ? 0.9
                : startVoltage >= 12.5 ? 0.96
                : startVoltage >= 12.25 ? 1.02 : 1.06;
    }

    // ---- Waiting ----
    public boolean running() {
        return opMode.opModeIsActive() && !abort;
    }

    public void tick() {
        holdGate();
        onWait.run();
    }

    public void waitWhile(BooleanSupplier condition, long timeoutMs) {
        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.milliseconds() < timeoutMs && condition.getAsBoolean()) {
            tick();
        }
    }

    public void pause(long ms) {
        waitWhile(() -> true, ms);
    }

    // ---- Gate ----
    private void moveGate(int ticks) {
        gateTarget = ticks;
        gateHeld = true;
        gate.setTargetPosition(ticks);
        gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        gate.setPower(GATE_MOVE_POWER);
    }

    public void openGate() {
        moveGate(GATE_OPEN_TICKS);
    }

    public void closeGate() {
        moveGate(GATE_CLOSED_TICKS);
    }

    /** Call every loop so the gate can't be pushed aside. */
    public void holdGate() {
        if (!gateHeld) return;
        if (gate.getTargetPosition() != gateTarget) gate.setTargetPosition(gateTarget);
        if (gate.getMode() != DcMotor.RunMode.RUN_TO_POSITION) gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (Math.abs(gate.getPower() - GATE_HOLD_POWER) > 0.001) gate.setPower(GATE_HOLD_POWER);
    }

    public void waitForGate() {
        ElapsedTime timer = new ElapsedTime();
        while (running() && gate.isBusy() && timer.milliseconds() < GATE_TIMEOUT_MS) {
            onWait.run();
        }
    }

    /** Makes the current position 0 and closes. */
    public void zeroGate() {
        gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        closeGate();
    }

    /** Drives into the hard stop, zeroes, then opens and closes. */
    public void homeGate() {
        gateHeld = false;
        intake.setPower(0);
        setDepollinator(false);
        gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        gate.setPower(GATE_HOME_POWER * powerAdjust);

        ElapsedTime timer = new ElapsedTime();
        waitWhile(() -> (timer.milliseconds() <= 250 || Math.abs(gate.getVelocity()) >= 10)
                && gate.getCurrentPosition() >= -(int) (GATE_OPEN_TICKS * 1.5), 1500);
        gate.setPower(0);

        zeroGate();
        openGate();
        waitForGate();
        closeGate();
        waitForGate();
    }

    public void setDepollinator(boolean out) {
        double position = out ? DEPOL_OUT : DEPOL_IN;
        depollinator1.setPosition(position);
        depollinator2.setPosition(position);
    }

    // ---- Shooter ----
    public static double rpmToTps(double rpm) {
        return rpm * TICKS_PER_REV / 60;
    }

    public void setShooterRpm(double rpm) {
        shooter.setVelocity(rpmToTps(rpm));
    }

    public void stopShooter() {
        shooter.setVelocity(0);
        shooter.setPower(0);
    }

    public void idleShooter() {
        setShooterRpm(IDLE_RPM);
    }

    public double rpmForDistance(double distM) {
        int last = TABLE_DIST_M.length - 1;
        double rpm = TABLE_RPM[last];
        if (distM <= TABLE_DIST_M[0]) {
            rpm = TABLE_RPM[0];
        } else {
            for (int i = 1; i <= last; i++) {
                if (distM <= TABLE_DIST_M[i]) {
                    double t = (distM - TABLE_DIST_M[i - 1]) / (TABLE_DIST_M[i] - TABLE_DIST_M[i - 1]);
                    rpm = TABLE_RPM[i - 1] + t * (TABLE_RPM[i] - TABLE_RPM[i - 1]);
                    break;
                }
            }
        }
        return Math.min(rpm * TABLE_SCALE + rpmTrim, MAX_RPM);
    }

    /** Runs the flywheel backwards at the given power for a set time. Intake runs at intakePower. */
    public void reverseShooter(double shooterPower, double intakePower, long ms) {
        shooter.setPower(0);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setPower(shooterPower);
        intake.setPower(intakePower);
        pause(ms);
        stopShooter();
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setPower(0);
    }

    // ---- Recovery boost ----
    public void resetBoost() {
        boostSteps = 0;
        boostArmed = false;
    }

    public boolean isBoosted() {
        return boostSteps > 0;
    }

    /** Call every loop while feeding. */
    public void updateBoost(double baseRpm) {
        double targetTps = rpmToTps(baseRpm * (1 + BOOST_STEP * boostSteps));
        double velocity = shooter.getVelocity();
        if (!boostArmed) {
            boostArmed = velocity >= RECOVER_FRACTION * targetTps;
        } else if (velocity < DIP_FRACTION * targetTps && boostSteps < MAX_BOOST_STEPS) {
            boostSteps++;
            setShooterRpm(baseRpm * (1 + BOOST_STEP * boostSteps));
            boostArmed = false;
        }
    }

    // ---- Full auto shot (call after aiming). Returns the rpm used. ----
    public double shoot(double distM) {
        double rpm = Math.max(0, rpmForDistance(distM) + SHOT_RPM_OFFSET);

        // Spin up from idle
        double targetTps = rpmToTps(rpm);
        setShooterRpm(rpm);
        waitWhile(() -> shooter.getVelocity() < targetTps * MIN_FEED_FRACTION, SPINUP_TIMEOUT_MS);

        if (!running()) {
            stopShooter();
            return rpm;
        }

        // Feed
        resetBoost();
        openGate();
        waitWhile(gate::isBusy, GATE_OPEN_WAIT_MS);
        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.milliseconds() < FEED_MS) {
            intake.setPower(1);
            tick();
            updateBoost(rpm);
        }

        intake.setPower(0);
        resetBoost();
        closeGate();   // closes while the robot moves on
        if (abort) stopShooter();
        else idleShooter();
        return rpm;
    }

    // ---- Aiming ----
    /** Turns until the target is centered (used by TeleOp). */
    public boolean aim() {
        setTurn(0);
        opMode.sleep(10);   // needed for aim to work

        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.milliseconds() < AIM_TIMEOUT_MS && !opMode.gamepad1.back) {
            Double error = readBearing();
            if (error == null) return false;

            if (Math.abs(error) <= AIM_TOLERANCE_DEG) {
                Double confirm = readBearing();
                if (confirm == null) return false;
                if (Math.abs(confirm) <= AIM_TOLERANCE_DEG) return true;
                continue;
            }

            // Stronger when the error or distance is larger
            double errorScale = clamp(Math.abs(error) / AIM_TOLERANCE_DEG, 0.3, 2.0);
            double distScale = clamp(targetDistance() / AIM_REF_DIST_M, 0.4, 2.0);
            double power = AIM_TURN_POWER * errorScale * distScale;
            setTurn(error < 0 ? power : -power);
            opMode.sleep(1);
            setTurn(0);
        }
        return false;
    }

    /** Meters to target, or 1 if there is no valid reading. */
    public double targetDistance() {
        for (int i = 0; i < 11; i++) {
            double dist = limelight.getDistance();
            if (dist >= 0.5) return dist;
        }
        return 1;
    }

    /** Average bearing of up to 5 readings, or null if none. */
    public Double readBearing() {
        double sum = 0;
        int count = 0;
        ElapsedTime timer = new ElapsedTime();
        while (count < 5 && timer.milliseconds() < AIM_READ_TIMEOUT_MS && running()) {
            tick();   // keeps Pedro updating in auto
            Double bearing = limelight.getBearing();
            if (bearing != null) {
                sum += bearing;
                count++;
            }
        }
        return count == 0 ? null : sum / count;
    }

    /** Positive = counter-clockwise. */
    private void setTurn(double power) {
        frontLeft.setPower(-power);
        backLeft.setPower(-power);
        frontRight.setPower(power);
        backRight.setPower(power);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    // ---- Limelight (BIOBUZZ cluster script) ----
    public static class Limelight {
        private static final long MAX_STALENESS_MS = 150;
        private static final double INCH_TO_METER = 0.0254;
        private static final double CAMERA_PITCH_DEG = 30.0;

        private final Limelight3A camera;

        Limelight(HardwareMap map) {
            camera = map.get(Limelight3A.class, "limelight");
            camera.setPollRateHz(50);
            camera.pipelineSwitch(0);
            camera.start();
        }

        /** 1 = blue, 2 = red. */
        public void setAlliance(int alliance) {
            camera.updatePythonInputs(new double[]{1, alliance, CAMERA_PITCH_DEG});
        }

        /** Fresh script output with a visible cluster, or null. */
        private double[] output() {
            LLResult result = camera.getLatestResult();
            if (result == null || result.getStaleness() > MAX_STALENESS_MS) return null;
            double[] out = result.getPythonOutput();
            if (out == null || out.length < 8 || out[0] < 0 || (int) out[1] <= 0) return null;
            // out[2] range (in), out[3] bearing, out[4] height (in), out[5] elevation
            for (int i = 2; i <= 5; i++) {
                if (!Double.isFinite(out[i])) return null;
            }
            return out[2] > 0 ? out : null;
        }

        public int getTagCount() {
            double[] out = output();
            return out == null ? 0 : (int) out[1];
        }

        /** Degrees, or null if no target. */
        public Double getBearing() {
            double[] out = output();
            return out == null ? null : -out[3];
        }

        /** Straight-line meters, or -999 if no target. */
        public double getDistance() {
            double[] out = output();
            return out == null ? -999 : Math.hypot(out[2], out[4]) * INCH_TO_METER;
        }
    }
}
