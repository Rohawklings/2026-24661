package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Forward And Spin", group = "Test")
public class ForwardAndSpin extends LinearOpMode {

    // Tuning
    private static final double POWER = 0.4;
    private static final long FORWARD_MS = 1000;  // longer = drives farther
    private static final long SPIN_MS = 2000;     // adjust until it turns exactly 360

    private DcMotor lu, lb, ru, rb;

    @Override
    public void runOpMode() {
        lu = hardwareMap.get(DcMotor.class, "LU");
        lb = hardwareMap.get(DcMotor.class, "LB");
        ru = hardwareMap.get(DcMotor.class, "RU");
        rb = hardwareMap.get(DcMotor.class, "RB");

        // Match these to the directions that passed your wheel test
        lu.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        ru.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor motor : new DcMotor[]{lu, lb, ru, rb}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();
        if (!opModeIsActive()) return;

        // Forward
        setPower(POWER, POWER);
        sleep(FORWARD_MS);

        // Brief pause so the spin starts cleanly
        setPower(0, 0);
        sleep(300);

        // Spin clockwise
        setPower(POWER, -POWER);
        sleep(SPIN_MS);

        setPower(0, 0);
    }

    private void setPower(double left, double right) {
        lu.setPower(left);
        lb.setPower(left);
        ru.setPower(right);
        rb.setPower(right);
    }
}