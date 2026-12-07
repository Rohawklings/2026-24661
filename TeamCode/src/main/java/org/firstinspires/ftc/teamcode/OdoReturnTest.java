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
    private String status = "Press X to record a position";

    @Override
    public void init() {
        LBmotor = hardwareMap.get(DcMotor.class, "LBmotor");
        LUmotor = hardwareMap.get(DcMotor.class, "LUmotor");
        RBmotor = hardwareMap.get(DcMotor.class, "RBmotor");
        RUmotor = hardwareMap.get(DcMotor.class, "RUmotor");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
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

        telemetry.addLine("X = record position, Y = return to it, B = cancel");
        telemetry.update();
    }

    @Override
    public void loop() {
        odo.update();

        // Current pose (Y corrected for the swingarm pod, good for mostly straight pushes)
        double curX = odo.getPosX(DistanceUnit.MM);
        double curY = odo.getPosY(DistanceUnit.MM) * Y_POD_SCALE;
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
            status = "Cancelled";
        }

        double errX = targetX - curX;
        double errY = targetY - curY;
        double errH = wrapAngle(targetH - curH);
        double dist = Math.hypot(errX, errY);

        if (returning) {
            boolean atTarget = dist < POS_TOLERANCE_MM && Math.abs(errH) < HEADING_TOLERANCE_RAD;
            boolean timedOut = System.currentTimeMillis() - returnStart > TIMEOUT_MS;

            if (atTarget) {
                returning = false;
                status = "Arrived";
                setDrive(0, 0, 0);
            } else if (timedOut) {
                returning = false;
                status = "Timed out";
                setDrive(0, 0, 0);
            } else {
                // Field-frame error -> robot-frame error.
                // Pinpoint: +X forward, +Y left, heading counterclockwise positive.
                double cos = Math.cos(curH);
                double sin = Math.sin(curH);
                double errForward = errX * cos + errY * sin;
                double errLeft = -errX * sin + errY * cos;

                double forward = clip(errForward * KP_POS, MAX_DRIVE_POWER);
                double strafeRight = clip(-errLeft * KP_POS, MAX_DRIVE_POWER);
                // Positive rx turns clockwise, heading is CCW positive, so flip the sign
                double turn = clip(-errH * KP_HEADING, MAX_TURN_POWER);

                setDrive(forward, strafeRight, turn);
            }
        } else {
            setDrive(0, 0, 0);
        }

        telemetry.addData("Status", status);
        telemetry.addData("Current (mm, mm, deg)", "%.0f, %.0f, %.1f",
                curX, curY, Math.toDegrees(curH));
        if (hasTarget) {
            telemetry.addData("Target (mm, mm, deg)", "%.0f, %.0f, %.1f",
                    targetX, targetY, Math.toDegrees(targetH));
            telemetry.addData("Error (mm, deg)", "%.0f, %.1f", dist, Math.toDegrees(errH));
        }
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


