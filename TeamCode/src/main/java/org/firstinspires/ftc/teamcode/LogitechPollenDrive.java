package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;

import java.util.List;

@TeleOp(name = "Logitech Pollen Drive", group = "Vision")
public class LogitechPollenDrive extends LinearOpMode {

    private static final ColorRange POLLEN_HSV = new ColorRange(
            ColorSpace.HSV,
            new Scalar(15, 110, 70),
            new Scalar(35, 255, 255)
    );

    // Camera
    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // Shape filter (balls only)
    private static final double MIN_CIRCULARITY = 0.45;  // 1.0 = perfect circle
    private static final double MAX_ASPECT_RATIO = 2.00; // 1.0 = as wide as tall
    private static final double MIN_DENSITY = 0.70;      // rejects ragged shapes

    // Tuning
    private static final int MIN_AREA = 150;         // smaller = sees farther
    private static final int MAX_AREA = CAMERA_WIDTH * CAMERA_HEIGHT;
    private static final double TURN_GAIN = 0.45;    // turn power at edge of image
    private static final double STRAFE_GAIN = 0.25;  // sideways power at edge of image
    private static final double DRIVE_SPEED = 0.35;
    private static final double CENTER_DEADBAND = 0.08;
    private static final int CLOSE_AREA = 20000;     // this big = about to hit it
    private static final double PUSH_SECONDS = 0.7;  // keep going after it leaves view

    // Scan
    private static final double SCAN_AFTER_SECONDS = 4.0;
    private static final double SCAN_POWER = 0.4;
    private static final double SCAN_SECONDS = 2.25;  // adjust until it spins exactly 360

    // If a ball slips out of view (not close), turn back toward it
    private static final double REACQUIRE_SECONDS = 0.8;
    private static final double REACQUIRE_POWER = 0.3;

    private DcMotor lu, lb, ru, rb;

    @Override
    public void runOpMode() {
        lu = hardwareMap.get(DcMotor.class, "LU");
        lb = hardwareMap.get(DcMotor.class, "LB");
        ru = hardwareMap.get(DcMotor.class, "RU");
        rb = hardwareMap.get(DcMotor.class, "RB");

        // Flip these if a wheel spins the wrong way
        lu.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        ru.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor motor : new DcMotor[]{lu, lb, ru, rb}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        ColorBlobLocatorProcessor colorLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(POLLEN_HSV)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(true)
                .setBlurSize(5)
                .build();

        VisionPortal portal = new VisionPortal.Builder()
                .addProcessor(colorLocator)
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .build();

        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        ElapsedTime sinceSeen = new ElapsedTime();
        boolean wasClose = false;
        ElapsedTime scanTime = new ElapsedTime();
        boolean scanning = false;
        double lastSide = 0;   // +1 = last seen on the right, -1 = left

        while (opModeIsActive()) {
            List<ColorBlobLocatorProcessor.Blob> blobs = colorLocator.getBlobs();
            ColorBlobLocatorProcessor.Util.filterByArea(MIN_AREA, MAX_AREA, blobs);
            blobs.removeIf(blob -> blob.getCircularity() < MIN_CIRCULARITY
                    || blob.getAspectRatio() > MAX_ASPECT_RATIO
                    || blob.getDensity() < MIN_DENSITY);

            telemetry.addData("Blobs Detected", blobs.size());

            if (blobs.isEmpty()) {
                if (wasClose && sinceSeen.seconds() < PUSH_SECONDS) {
                    drive(DRIVE_SPEED, 0, 0);
                    telemetry.addData("State", "Final push");
                } else if (lastSide != 0 && !wasClose && sinceSeen.seconds() < REACQUIRE_SECONDS) {
                    drive(0, 0, lastSide * REACQUIRE_POWER);
                    telemetry.addData("State", "Turning back to pollen");
                } else if (scanning && scanTime.seconds() < SCAN_SECONDS) {
                    drive(0, 0, SCAN_POWER);
                    telemetry.addData("State", "Scanning");
                } else if (scanning) {
                    // Full loop found nothing: stop and wait before scanning again
                    drive(0, 0, 0);
                    scanning = false;
                    wasClose = false;
                    lastSide = 0;
                    sinceSeen.reset();
                } else {
                    drive(0, 0, 0);
                    telemetry.addData("State", "No pollen");
                    if (sinceSeen.seconds() >= SCAN_AFTER_SECONDS) {
                        scanning = true;
                        scanTime.reset();
                    }
                }
            } else {
                scanning = false;

                // Blobs are sorted largest first by default, so this is usually the closest
                ColorBlobLocatorProcessor.Blob target = blobs.get(0);
                RotatedRect box = target.getBoxFit();
                int area = target.getContourArea();

                // -1 = far left, 0 = centered, +1 = far right
                double xError = (box.center.x - CAMERA_WIDTH / 2.0) / (CAMERA_WIDTH / 2.0);

                double turn = 0;
                double strafe = 0;
                if (Math.abs(xError) > CENTER_DEADBAND) {
                    turn = xError * TURN_GAIN;
                    strafe = xError * STRAFE_GAIN;
                }

                // Always move forward, a bit slower when the pollen is off to the side
                double forward = DRIVE_SPEED * Math.max(0.4, 1.0 - Math.abs(xError));

                drive(forward, strafe, turn);
                lastSide = Math.signum(xError);

                wasClose = area > CLOSE_AREA || box.center.y > CAMERA_HEIGHT * 0.75;
                sinceSeen.reset();

                telemetry.addData("State", "Chasing");
                telemetry.addData("Target", "X: %.1f, Y: %.1f, Area: %d",
                        box.center.x, box.center.y, area);
                telemetry.addData("Power", "forward: %.2f, strafe: %.2f, turn: %.2f",
                        forward, strafe, turn);
            }

            telemetry.update();
            sleep(20);
        }

        drive(0, 0, 0);
        portal.close();
    }

    // forward: + ahead, strafe: + right, turn: + clockwise
    private void drive(double forward, double strafe, double turn) {
        double max = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));

        lu.setPower((forward + strafe + turn) / max);
        lb.setPower((forward - strafe + turn) / max);
        ru.setPower((forward - strafe - turn) / max);
        rb.setPower((forward + strafe - turn) / max);
    }
}