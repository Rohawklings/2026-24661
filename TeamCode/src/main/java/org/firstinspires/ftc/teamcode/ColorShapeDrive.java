package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Color Shape Drive")
public class ColorShapeDrive extends LinearOpMode {
    static final int PIPELINE = 5;            // slot holding the Python script
    static final double FORWARD_POWER = 0.3;
    static final double TURN_GAIN = 0.35;
    static final double MAX_TURN = 0.3;
    static final double STOP_AREA = 0.15;     // stop when the object fills 15% of the view
    static final String[] SHAPES = {"none", "triangle", "rectangle", "circle", "other"};

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        Follower follower = Constants.create(hardwareMap);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        double[] toCamera = new double[8];    // all zero = clear any old lock
        while (opModeInInit()) {
            limelight.updatePythonInputs(toCamera);
            sleep(20);
        }

        int lockNumber = 0;
        boolean driving = false;

        while (opModeIsActive()) {
            if (gamepad1.xWasPressed()) {
                lockNumber++;
                driving = false;              // never drive while re-locking
            }
            if (gamepad1.yWasPressed()) driving = !driving;

            toCamera[0] = lockNumber;
            limelight.updatePythonInputs(toCamera);

            LLResult result = limelight.getLatestResult();
            double[] data = result == null ? null : result.getPythonOutput();
            boolean locked = data != null && data.length >= 6
                    && lockNumber > 0 && (int) data[0] == lockNumber
                    && result.getStaleness() < 250;
            boolean found = locked && data[1] > 0.5;

            double forward = 0, turn = 0;
            if (driving && found) {
                double x = data[2];           // positive = object is to the right
                turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, -TURN_GAIN * x));
                if (data[3] < STOP_AREA) {
                    // Slow down when pointed well off the object
                    forward = FORWARD_POWER * Math.max(0, 1 - Math.abs(x) * 1.5);
                }
            }
            follower.manual(ManualDrive.fieldCentric(forward, 0, turn, 0));
            follower.update();

            telemetry.addData("Driving (Y)", driving);
            telemetry.addData("Locked (X)", locked ? "hue " + (int) data[4] + " " + SHAPES[(int) data[5]] : "no");
            telemetry.addData("Found", found);
            if (found) telemetry.addData("x / area", "%.2f / %.3f", data[2], data[3]);
            telemetry.update();
        }
        limelight.stop();
    }
}