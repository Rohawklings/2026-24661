package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.InputStream;
import java.util.Scanner;

@TeleOp(name = "Upload Limelight Script")
public class UploadLimelightScript extends LinearOpMode {
    static final int SLOT = 5;
    static final String FILE = "color_shape_tracker.py";   // in TeamCode/src/main/assets

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        waitForStart();

        String message;
        try (InputStream in = hardwareMap.appContext.getAssets().open(FILE);
             Scanner scanner = new Scanner(in, "UTF-8")) {
            String code = scanner.useDelimiter("\\A").next();
            boolean ok = limelight.uploadPython(code, SLOT);
            limelight.pipelineSwitch(SLOT);
            message = ok ? "Uploaded to slot " + SLOT : "Upload FAILED, check the connection";
        } catch (Exception e) {
            message = "Could not read or send the script: " + e.getMessage();
        }

        while (opModeIsActive()) {
            telemetry.addLine(message);
            telemetry.update();
            sleep(200);
        }
    }
}