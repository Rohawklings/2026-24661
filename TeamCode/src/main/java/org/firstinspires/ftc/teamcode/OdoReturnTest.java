package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Odometry test.
 *   X = record the current position + heading
 *   (push the robot around by hand, motors are limp)
 *   Y = robot drives back to the recorded position + heading
 *   B = cancel the return (motors go limp again)
 */
@TeleOp(name = "Odo Return Test", group = "Test")
public class OdoReturnTest extends OpMode {

    // ---- Odometry pod constants (same as MecanumDriveTeleOp) ----
    static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
    static final double SWINGARM_TICKS_PER_MM = 13.26291192;
    static final double Y_POD_SCALE = FOUR_BAR_TICKS_PER_MM / SWINGARM_TICKS_PER_MM;

    // ---- Return controller tuning ----
    static final double KP_POS = 0.004;          // motor power per mm of error
    static final double KP_HEADING = 0.8;        // motor power per radian of error
    static final double MAX_DRIVE_POWER = 0.4;   // cap so the test is safe
    static final double MAX_TURN_POWER = 0.3;
    static final double POS_TOLERANCE_MM = 20;
    static final double HEADING_TOLERANCE_RAD = Math.toRadians(2);
    static final long TIMEOUT_MS = 8000;

    private DcMotor LBmotor, LUmotor, RBmotor, RUmotor;
    private GoBildaPinpointDriver odo;

    private boolean hasTarget = false;
    private boolean returning = false;
    private double targetX, targetY, targetH;   // mm, mm, rad
    private long returnStart = 0;
    private long lastReturnMs = -1;              // how long the last return ran
    private String status = "Press X to record a position";

    // ---- Values kept in fields so telemetry can show them ----
    private double rawY;                         // Y before pod scale correction
    private double errForward, errLeft;          // robot-frame error (mm)
    private double cmdForward, cmdStrafe, cmdTurn; // what the controller is asking for
    private long lastLoopNs = 0;
    private double loopMs = 0;

    @Override
    public void init() {
        LBmotor = hardwareMap.get(DcMotor.class, "LBmotor");
        LUmotor = hardwareMap.get(DcMotor.class, "LUmotor");
        RBmotor = hardwareMap.get(DcMotor.class, "RBmotor");
        RUmotor = hardwareMap.get(DcMotor.class, "RUmotor");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);   // TODO: remeasure
        odo.resetPosAndIMU();

        LBmotor.setDirection(DcMotorSimple.Direction.REVERSE);
        LUmotor.setDirection(DcMotorSimple.Direction.REVERSE);
        RBmotor.setDirection(DcMotorSimple.Direction.FORWARD);
        RUmotor.setDirection(DcMotorSimple.Direction.FORWARD);

        DcMotor[] motors = {LBmotor, LUmotor, RBmotor, RUmotor};
        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // FLOAT so the robot can be pushed by hand
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Send telemetry to the Driver Hub every 50 ms so it feels live
        telemetry.setMsTransmissionInterval(50);

        telemetry.addLine("X = record position, Y = return to it, B = cancel");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Lets you confirm the Pinpoint is READY (not calibrating / faulted) before pressing start
        odo.update();
        telemetry.addData("Pinpoint", "%s @ %.0f Hz", odo.getDeviceStatus(), odo.getFrequency());
        telemetry.addData("Pose (mm, mm, deg)", "%.0f, %.0f, %.1f",
                odo.getPosX(DistanceUnit.MM),
                odo.getPosY(DistanceUnit.MM) * Y_POD_SCALE,
                odo.getHeading(AngleUnit.DEGREES));
        telemetry.addLine("X = record position, Y = return to it, B = cancel");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---- Loop timing ----
        long nowNs = System.nanoTime();
        if (lastLoopNs != 0) loopMs = (nowNs - lastLoopNs) / 1e6;
        lastLoopNs = nowNs;

        odo.update();

        // Current pose (Y corrected for the swingarm pod, good for mostly straight pushes)
        double curX = odo.getPosX(DistanceUnit.MM);
        rawY = odo.getPosY(DistanceUnit.MM);
        double curY = rawY * Y_POD_SCALE;
        double curH = odo.getHeading(AngleUnit.RADIANS);

        if (gamepad1.xWasPressed()) {
            targetX = curX;
            targetY = curY;
            targetH = curH;
            hasTarget = true;
            returning = false;
            status = "Position recorded. Push the robot, then press Y";
        }

        if (gamepad1.yWasPressed()) {
            if (hasTarget) {
                returning = true;
                returnStart = System.currentTimeMillis();
                status = "Returning...";
            } else {
                status = "Nothing recorded yet. Press X first";
            }
        }

        if (gamepad1.bWasPressed() && returning) {
            returning = false;
            lastReturnMs = System.currentTimeMillis() - returnStart;
            status = "Cancelled";
        }

        // ---- Errors (computed every loop so telemetry always has them) ----
        double errX = targetX - curX;
        double errY = targetY - curY;
        double errH = wrapAngle(targetH - curH);
        double dist = Math.hypot(errX, errY);

        // Field-frame error -> robot-frame error.
        // Pinpoint: +X forward, +Y left, heading counterclockwise positive.
        double cos = Math.cos(curH);
        double sin = Math.sin(curH);
        errForward = errX * cos + errY * sin;
        errLeft = -errX * sin + errY * cos;

        boolean posOk = dist < POS_TOLERANCE_MM;
        boolean headingOk = Math.abs(errH) < HEADING_TOLERANCE_RAD;

        cmdForward = 0;
        cmdStrafe = 0;
        cmdTurn = 0;

        if (returning) {
            long elapsed = System.currentTimeMillis() - returnStart;
            boolean atTarget = posOk && headingOk;
            boolean timedOut = elapsed > TIMEOUT_MS;

            if (atTarget) {
                returning = false;
                lastReturnMs = elapsed;
                status = "Arrived";
            } else if (timedOut) {
                returning = false;
                lastReturnMs = elapsed;
                status = "Timed out";
            } else {
                cmdForward = clip(errForward * KP_POS, MAX_DRIVE_POWER);
                cmdStrafe = clip(-errLeft * KP_POS, MAX_DRIVE_POWER);
                // Positive rx turns clockwise, heading is CCW positive, so flip the sign
                cmdTurn = clip(-errH * KP_HEADING, MAX_TURN_POWER);
            }
        }

        setDrive(cmdForward, cmdStrafe, cmdTurn);

        // =========================== TELEMETRY ===========================
        telemetry.addData("Status", status);
        telemetry.addData("State", "%s | target %s",
                returning ? "RETURNING" : "IDLE", hasTarget ? "SET" : "NONE");
        if (returning) {
            telemetry.addData("Return time", "%.1f / %.1f s",
                    (System.currentTimeMillis() - returnStart) / 1000.0, TIMEOUT_MS / 1000.0);
        } else if (lastReturnMs >= 0) {
            telemetry.addData("Last return", "%.1f s", lastReturnMs / 1000.0);
        }

        telemetry.addLine("--- ODOMETRY ---");
        telemetry.addData("Pinpoint", "%s @ %.0f Hz | loop %.1f ms",
                odo.getDeviceStatus(), odo.getFrequency(), loopMs);
        telemetry.addData("Pose (mm, mm, deg)", "%.0f, %.0f, %.1f",
                curX, curY, Math.toDegrees(curH));
        telemetry.addData("Raw Y (uncorrected)", "%.0f mm", rawY);
        telemetry.addData("Vel (mm/s)", "X %.0f, Y %.0f",
                odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM));

        if (hasTarget) {
            telemetry.addLine("--- TARGET / ERROR ---");
            telemetry.addData("Target (mm, mm, deg)", "%.0f, %.0f, %.1f",
                    targetX, targetY, Math.toDegrees(targetH));
            telemetry.addData("Error field X, Y", "%.0f, %.0f mm", errX, errY);
            telemetry.addData("Error robot fwd, left", "%.0f, %.0f mm", errForward, errLeft);
            telemetry.addData("Error dist, heading", "%.0f mm, %.1f deg", dist, Math.toDegrees(errH));
            telemetry.addData("In tolerance", "pos %s | heading %s",
                    posOk ? "YES" : "no", headingOk ? "YES" : "no");
        }

        telemetry.addLine("--- OUTPUT ---");
        telemetry.addData("Cmd fwd, strafe, turn", "%.2f, %.2f, %.2f",
                cmdForward, cmdStrafe, cmdTurn);
        telemetry.addData("Motors LU, RU", "%.2f, %.2f", LUmotor.getPower(), RUmotor.getPower());
        telemetry.addData("Motors LB, RB", "%.2f, %.2f", LBmotor.getPower(), RBmotor.getPower());

        telemetry.addLine("--- TUNING ---");
        telemetry.addData("KP pos, heading", "%.4f, %.2f", KP_POS, KP_HEADING);
        telemetry.addData("Max drive, turn", "%.2f, %.2f", MAX_DRIVE_POWER, MAX_TURN_POWER);
        telemetry.addData("Tolerance", "%.0f mm, %.1f deg | timeout %.0f s",
                POS_TOLERANCE_MM, Math.toDegrees(HEADING_TOLERANCE_RAD), TIMEOUT_MS / 1000.0);
        telemetry.addData("Y pod scale", "%.4f", Y_POD_SCALE);

        telemetry.update();
    }

    @Override
    public void stop() {
        setDrive(0, 0, 0);
    }

    // Same mecanum as MecanumDriveTeleOp (y = forward, x = strafe right, rx = clockwise)
    private void setDrive(double y, double x, double rx) {
        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        LUmotor.setPower((y + x + rx) / denom);
        LBmotor.setPower((y - x + rx) / denom);
        RUmotor.setPower((y - x - rx) / denom);
        RBmotor.setPower((y + x - rx) / denom);
    }

    private static double clip(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }

    private static double wrapAngle(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}