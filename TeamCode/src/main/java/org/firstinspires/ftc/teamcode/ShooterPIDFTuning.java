
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Shooter PIDF Tuning", group = "Testing")
public class ShooterPIDFTuning extends LinearOpMode {

    private DcMotorEx shooter;

    // Initial PIDF values
    private double P = 0.0;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 0.0;

    // Original values for reset
    private double defaultP = 0.0;
    private double defaultI = 0.0;
    private double defaultD = 0.0;
    private double defaultF = 0.0;

    private double targetRPM = 0;

    private boolean shooterOn = false;

    private double step = 0.1;

    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousLB = false;
    private boolean previousRB = false;
    private boolean previousBack = false;

    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;

    @Override
    public void runOpMode() {

        shooter = hardwareMap.get(DcMotorEx.class, "outtake");

        // Use the same motor direction configured in your main robot code.
        shooter.setPower(0);

        // Initial values: enter your current working PIDF values here.
        P = defaultP = 0.0;
        I = defaultI = 0.0;
        D = defaultD = 0.0;
        F = defaultF = 0.0;

        shooter.setVelocityPIDFCoefficients(P, I, D, F);

        telemetry.addLine("SHOOTER PIDF TUNER");
        telemetry.addLine("A = Apply PIDF");
        telemetry.addLine("B = Reset PIDF");
        telemetry.addLine("Press START to begin");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =====================================
            // PIDF ADJUSTMENT
            // =====================================

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            boolean x = gamepad1.x;
            boolean y = gamepad1.y;

            // P adjustment
            if (!x && !y) {
                if (up && !previousUp) P += step;
                if (down && !previousDown) P -= step;
            }

            // I adjustment: hold Y
            if (y) {
                if (up && !previousUp) I += step;
                if (down && !previousDown) I -= step;
            }

            // D adjustment: hold X
            if (x) {
                if (up && !previousUp) D += step;
                if (down && !previousDown) D -= step;
            }

            // F adjustment
            if (right && !previousRight) F += step;
            if (left && !previousLeft) F -= step;

            previousUp = up;
            previousDown = down;
            previousLeft = left;
            previousRight = right;

            // =====================================
            // STEP SIZE
            // =====================================

            if (gamepad1.right_bumper && !previousRB) {
                step *= 10;
            }

            if (gamepad1.back && !previousBack) {
                step /= 10;
            }

            previousRB = gamepad1.right_bumper;
            previousBack = gamepad1.back;

            // =====================================
            // APPLY PIDF
            // =====================================

            if (gamepad1.a && !previousA) {
                shooter.setVelocityPIDFCoefficients(P, I, D, F);
            }

            previousA = gamepad1.a;

            // =====================================
            // RESET PIDF
            // =====================================

            if (gamepad1.b && !previousB) {
                P = defaultP;
                I = defaultI;
                D = defaultD;
                F = defaultF;

                shooter.setVelocityPIDFCoefficients(P, I, D, F);
            }

            previousB = gamepad1.b;

            // =====================================
            // SHOOTER ON / OFF
            // =====================================

            if (gamepad1.left_bumper && !previousLB) {

                shooterOn = !shooterOn;

                if (shooterOn) {
                    shooter.setVelocity(
                            targetRPM * 28.0 / 60.0
                    );
                } else {
                    shooter.setVelocity(0);
                }
            }

            previousLB = gamepad1.left_bumper;

            // =====================================
            // TELEMETRY
            // =====================================

            double actualRPM =
                    shooter.getVelocity() * 60.0 / 28.0;

            telemetry.addLine("========== PIDF TUNER ==========");

            telemetry.addData("P", "%.5f", P);
            telemetry.addData("I", "%.5f", I);
            telemetry.addData("D", "%.5f", D);
            telemetry.addData("F", "%.5f", F);

            telemetry.addLine("-------------------------------");

            telemetry.addData("Step size", "%.5f", step);
            telemetry.addData("Applied", "Press A to apply");
            telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");

            telemetry.addLine("-------------------------------");

            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Actual RPM", "%.0f", actualRPM);
            telemetry.addData("RPM Error", "%.0f",
                    targetRPM - actualRPM);

            telemetry.addLine("-------------------------------");
            telemetry.addLine("UP/DOWN = P");
            telemetry.addLine("Y + UP/DOWN = I");
            telemetry.addLine("X + UP/DOWN = D");
            telemetry.addLine("LEFT/RIGHT = F");
            telemetry.addLine("A = APPLY | B = RESET");
            telemetry.addLine("LB = SHOOTER ON/OFF");
            telemetry.addLine("RB = STEP x10");
            telemetry.addLine("BACK = STEP /10");

            telemetry.update();
        }

        shooter.setPower(0);
    }
}
