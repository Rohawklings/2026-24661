package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

/** Left stick = drive/strafe, right stick = turn, X = sample color, Y = chase on/off. */
@TeleOp(name = "Color Chase")
public class ColorChaseTeleOp extends LinearOpMode {
    static final double DRIVE_POWER = 0.7;     // manual speed
    static final double CHASE_POWER = 0.25;    // max forward speed while chasing
    static final double TURN_KP = 0.35;        // how hard it turns toward the blob
    static final double MAX_TURN = 0.3;
    static final double STOP_AREA = 0.20;      // stop when the blob fills 20% of the view
    static final double CAMERA_DIR = 1;        // use -1 if the camera faces the back

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        fl = motor("LUmotor", DcMotor.Direction.REVERSE);
        fr = motor("RUmotor", DcMotor.Direction.FORWARD);
        bl = motor("LBmotor", DcMotor.Direction.REVERSE);
        br = motor("RBmotor", DcMotor.Direction.FORWARD);

        ColorProcessor color = new ColorProcessor();
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(320, 240))
                .addProcessor(color)
                .build();

        telemetry.addLine("X = sample color in the middle, Y = chase on/off");
        telemetry.update();
        waitForStart();

        boolean chasing = false;
        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) color.sampleRequested = true;
            if (gamepad1.yWasPressed()) chasing = !chasing && color.hasColor;

            Blob blob = color.blob;
            boolean seen = blob != null && System.currentTimeMillis() - blob.timeMs < 300;

            if (!chasing) {
                drive(-gamepad1.left_stick_y * DRIVE_POWER,
                        gamepad1.left_stick_x * DRIVE_POWER,
                        gamepad1.right_stick_x * DRIVE_POWER);
            } else if (seen) {
                double turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, TURN_KP * blob.offset));
                double forward = blob.area >= STOP_AREA ? 0
                        : CHASE_POWER * (1 - Math.abs(blob.offset)) * CAMERA_DIR;
                drive(forward, 0, turn);
            } else {
                drive(0, 0, 0);   // lost it: wait until it shows up again
            }

            telemetry.addData("Mode", chasing ? "CHASING" : "manual");
            telemetry.addData("Color", color.description);
            telemetry.addData("Blob", seen
                    ? String.format("offset %.2f, size %.1f%%", blob.offset, blob.area * 100)
                    : "not seen");
            telemetry.update();
        }

        drive(0, 0, 0);
        portal.close();
    }

    private DcMotor motor(String name, DcMotor.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    private void drive(double forward, double strafe, double turn) {
        double max = Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        fl.setPower((forward + strafe + turn) / max);
        fr.setPower((forward - strafe - turn) / max);
        bl.setPower((forward - strafe + turn) / max);
        br.setPower((forward + strafe - turn) / max);
    }

    static class Blob {
        double offset;   // -1 = far left, 0 = centered, 1 = far right
        double area;     // fraction of the image
        long timeMs;
        Rect box;
    }

    static class ColorProcessor implements VisionProcessor {
        volatile boolean sampleRequested = false;
        volatile boolean hasColor = false;
        volatile String description = "none (press X)";
        volatile Blob blob;

        private double hue, sat, val;
        private final Mat hsv = new Mat(), mask = new Mat(), mask2 = new Mat(), hierarchy = new Mat();
        private final Mat kernel = Mat.ones(3, 3, CvType.CV_8U);
        private final Paint paint = new Paint();

        @Override
        public void init(int width, int height, CameraCalibration calibration) { }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            Imgproc.cvtColor(frame, hsv, Imgproc.COLOR_RGB2HSV);
            if (sampleRequested) {
                sampleRequested = false;
                sample(frame);
            }
            if (!hasColor) return null;

            // Hue wraps around at 180 (red), so it may need two ranges
            double sLow = Math.max(60, sat - 70), vLow = Math.max(50, val - 80);
            double low = hue - 10, high = hue + 10;
            Core.inRange(hsv, new Scalar(Math.max(0, low), sLow, vLow),
                    new Scalar(Math.min(179, high), 255, 255), mask);
            if (low < 0 || high > 179) {
                Core.inRange(hsv, new Scalar(low < 0 ? low + 180 : 0, sLow, vLow),
                        new Scalar(low < 0 ? 179 : high - 180, 255, 255), mask2);
                Core.bitwise_or(mask, mask2, mask);
            }
            Imgproc.erode(mask, mask, kernel);
            Imgproc.dilate(mask, mask, kernel);

            List<MatOfPoint> contours = new ArrayList<>();
            Imgproc.findContours(mask, contours, hierarchy,
                    Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
            MatOfPoint biggest = null;
            double biggestArea = 0.002 * frame.width() * frame.height();   // ignore specks
            for (MatOfPoint c : contours) {
                double a = Imgproc.contourArea(c);
                if (a > biggestArea) {
                    biggest = c;
                    biggestArea = a;
                }
            }

            Blob found = null;
            if (biggest != null) {
                found = new Blob();
                found.box = Imgproc.boundingRect(biggest);
                double half = frame.width() / 2.0;
                found.offset = (found.box.x + found.box.width / 2.0 - half) / half;
                found.area = biggestArea / (frame.width() * frame.height());
                found.timeMs = System.currentTimeMillis();
            }
            for (MatOfPoint c : contours) c.release();
            blob = found;
            return found;
        }

        /** Averages a small square in the middle of the view. */
        private void sample(Mat frame) {
            Mat center = frame.submat(new Rect(frame.width() / 2 - 10, frame.height() / 2 - 10, 20, 20));
            Mat pixel = new Mat(1, 1, center.type(), Core.mean(center));
            Imgproc.cvtColor(pixel, pixel, Imgproc.COLOR_RGB2HSV);
            double[] c = pixel.get(0, 0);
            center.release();
            pixel.release();
            blob = null;
            hasColor = c[1] >= 60 && c[2] >= 50;
            if (hasColor) {
                hue = c[0];
                sat = c[1];
                val = c[2];
                description = String.format("H %.0f  S %.0f  V %.0f", hue, sat, val);
            } else {
                description = "too gray or dark, sample again";
            }
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scale, float density, Object userContext) {
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(4);
            paint.setColor(Color.WHITE);
            float cx = 160 * scale;   // middle of the 320x240 image
            float cy = 120 * scale;
            canvas.drawRect(cx - 10 * scale, cy - 10 * scale, cx + 10 * scale, cy + 10 * scale, paint);
            if (userContext instanceof Blob) {
                Rect b = ((Blob) userContext).box;
                paint.setColor(Color.GREEN);
                canvas.drawRect(b.x * scale, b.y * scale,
                        (b.x + b.width) * scale, (b.y + b.height) * scale, paint);
            }
        }
    }
}