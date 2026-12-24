package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;

import java.util.List;

@TeleOp(name = "Logitech Pollen Detect", group = "Vision")
public class LogitechPollenDetect extends LinearOpMode {

    private static final ColorRange POLLEN_HSV = new ColorRange(
            ColorSpace.HSV,
            new Scalar(15, 100, 100),  // Lower HSV bound (H: 0-180, S: 0-255, V: 0-255)
            new Scalar(35, 255, 255)   // Upper HSV bound
    );

    @Override
    public void runOpMode() {
        ColorBlobLocatorProcessor colorLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(POLLEN_HSV)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(true)
                .build();

        VisionPortal portal = new VisionPortal.Builder()
                .addProcessor(colorLocator)
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .build();

        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            List<ColorBlobLocatorProcessor.Blob> blobs = colorLocator.getBlobs();

            ColorBlobLocatorProcessor.Util.filterByArea(500, 50000, blobs);

            telemetry.addData("Blobs Detected", blobs.size());

            for (int i = 0; i < blobs.size(); i++) {
                RotatedRect box = blobs.get(i).getBoxFit();
                telemetry.addData("Pollen " + i, "X: %.1f, Y: %.1f, Area: %d",
                        box.center.x, box.center.y, blobs.get(i).getContourArea());
            }

            telemetry.update();
            sleep(50);
        }

        portal.close();
    }
}
