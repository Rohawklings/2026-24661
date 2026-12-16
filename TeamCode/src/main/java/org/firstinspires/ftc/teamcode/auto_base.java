package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;


public abstract class auto_base extends LinearOpMode {
    ftc_2025_functions fns = new ftc_2025_functions();

    // ---- Tunables ----
    static final double DEPOL_EXTENDED  = 0.5;   // same as teleop Y pulse
    static final double DEPOL_RETRACTED = 0.1;   // same as teleop retract
    static final long   DEPOL_EXTEND_MS = 500;   // time for the servo to extend and do its job
    static final long   DEPOL_BACK_MS   = 300;   // how far to back away
    static final long   DEPOL_LIFT_MS   = 300;   // time for the servo to retract
    static final long   DEPOL_FWD_MS    = 300;   // how far forward before intaking
    static final double DRIVE_POWER      = 0.4;
    static final long   DRIVE_FWD_MS     = 1500;   // tune: how far "forward for a bit" goes
    static final double PRESPIN_SCALE    = 0.95;  // same idea as teleop SHOOTER_SCALE
    static final int    SHOT_CYCLES      = 1;     // raise to 3 if one feed cycle doesn't clear the preload
    static final long SETTLE_MS = 150;   // let the bot stop rocking before aiming
    static final long ROTATE_MS  = 1000;
    static final long DRIVE_DEPOL_MS=100;
    static final long INTAKE_TIME=1000;
    static final long REROTATE_MS=500;

    // ---- Park tunables ----
    static final boolean PARK_TURN_CLOCKWISE = false;  // flip if the bot turns the wrong way
    static final double  PARK_TURN_POWER     = 0.4;
    static final long    PARK_TURN_MS        = 700;    // tune: time to turn ~90 degrees
    static final double  PARK_POWER          = 0.4;
    static final long    PARK_STRAFE_MS      = 1200;   // tune: how far right to strafe

    private Follower follower;

    /** true = blue alliance (Limelight pipeline 2), false = red (pipeline 1). */
    protected abstract boolean isBlue();

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        DcMotor FrontLeft  = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor FrontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor BackLeft   = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor BackRight  = hardwareMap.get(DcMotor.class, "RBmotor");
        DcMotorEx Shoot    = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotor Intake     = hardwareMap.get(DcMotor.class, "intake");
        DcMotor Gate       = hardwareMap.get(DcMotor.class, "transfer");
        Servo depollinator = hardwareMap.get(Servo.class, "depop");
        Servo depollinator2 = hardwareMap.get(Servo.class, "depop2");
        VoltageSensor battery = hardwareMap.get(VoltageSensor.class, "Control Hub");

        // 1 = red, 2 = blue (matches teleop pipeline numbering)
        Limelight lime = new Limelight(hardwareMap, 0);
        lime.setAlliance(isBlue() ? 1 : 2);

        for (DcMotor m : new DcMotor[]{FrontLeft, FrontRight, BackLeft, BackRight}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                FrontLeft, FrontRight, BackLeft, BackRight, Shoot, Intake, Gate);

        double powerAdj = fns.adjust_power(battery.getVoltage(), telemetry);

        telemetry.addLine("Ready. Preload loaded, gate closed.");
        telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Lock gate at its init position and tuck the depollinator
        fns.zero_gate(Gate);
        //depollinator.setPosition(0.5);

        // 1) Drive forward off the starting position
        fns.move_forward(FrontLeft, FrontRight, BackLeft, BackRight, DRIVE_POWER);
        sleep(DRIVE_FWD_MS);
        fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);
        fns.rotate_clockwise(FrontLeft,FrontRight,BackLeft,BackRight,DRIVE_POWER);
        sleep(ROTATE_MS);
        // 2) Pre-spin the flywheel (no waiting) while we aim
        fns.set_shooter_speed(fns.near_shot_shooter_rpm * PRESPIN_SCALE,
                false, Shoot, telemetry, gamepad1);

        // 3) Auto-aim at the target tag (rotation only, skip Y)
        ftc_2025_functions.AimResultPair aim = fns.auto_aim(
                isBlue(), true, FrontLeft, FrontRight, BackLeft, BackRight,
                lime, telemetry, gamepad1);

        if (opModeIsActive()) {
            if (!aim.isSuccess()) {
                telemetry.addLine("Aim failed - shooting anyway from current heading");
                telemetry.update();
            }

            // 4) Set RPM from distance table and wait for the flywheel
            double dist = fns.get_dist_safe(lime, true);
            double rpm = fns.rpm_for_distance(dist);
            telemetry.addData("Shot dist / rpm", "%.2f / %.0f", dist, rpm);
            telemetry.update();

            // 5) Shoot the preload
            for (int i = 0; i < SHOT_CYCLES && opModeIsActive(); i++) {
                fns.set_shooter_speed(rpm, true, Shoot, telemetry, gamepad1);
                fns.make_near_shot(powerAdj, true, true, Intake, Gate);
            }
            fns.rotate_counter_clockwise(FrontLeft,FrontRight,BackLeft,BackRight,DRIVE_POWER);
            sleep(REROTATE_MS);
            //move back 1/5 of orig dist
            fns.strafe_left(FrontLeft, FrontRight, BackLeft, BackRight, DRIVE_POWER);
            sleep(DRIVE_FWD_MS*4);
            //fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);
            //move to depol
            fns.move_forward(FrontLeft, FrontRight, BackLeft, BackRight, DRIVE_POWER);
            sleep(DRIVE_DEPOL_MS);
            //fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);
            //depol
            // extend the depollinator and hold so it can knock the balls loose
            depollinator.setPosition(DEPOL_EXTENDED);
            depollinator2.setPosition(DEPOL_EXTENDED);
            sleep(DEPOL_EXTEND_MS);
            // back away from the depollinator
            fns.move_forward(FrontLeft, FrontRight, BackLeft, BackRight, -DRIVE_POWER);
            sleep(DEPOL_BACK_MS);
            fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);
            // lift the depollinator back up
            depollinator.setPosition(DEPOL_RETRACTED);
            depollinator2.setPosition(DEPOL_RETRACTED);
            sleep(DEPOL_LIFT_MS);
            // go forward a bit, then the existing intake block below picks the balls up
            fns.move_forward(FrontLeft, FrontRight, BackLeft, BackRight, DRIVE_POWER);
            sleep(DEPOL_FWD_MS);
            fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);
            //intake
            Intake.setPower(1*powerAdj);
            sleep(INTAKE_TIME);
            Intake.setPower(0);
            //shoot
            aim = fns.auto_aim(
                    isBlue(), true, FrontLeft, FrontRight, BackLeft, BackRight,
                    lime, telemetry, gamepad1);
            if (!aim.isSuccess()) {
                telemetry.addLine("Aim failed - shooting anyway from current heading");
                telemetry.update();
            }
            //Set RPM from distance table and wait for the flywheel
            dist = fns.get_dist_safe(lime, true);
            rpm = fns.rpm_for_distance(dist);
            telemetry.addData("Shot dist / rpm", "%.2f / %.0f", dist, rpm);
            telemetry.update();

            //Shoot the preload
            for (int i = 0; i < SHOT_CYCLES && opModeIsActive(); i++) {
                fns.set_shooter_speed(rpm, true, Shoot, telemetry, gamepad1);
                fns.make_near_shot(powerAdj, true, true, Intake, Gate);
            }

            // 7) Park: spin the shooter down, turn to ~90 degrees, then strafe right into the park zone
            Shoot.setVelocity(0);
            Shoot.setPower(0);

            if (PARK_TURN_CLOCKWISE) {
                fns.rotate_clockwise(FrontLeft, FrontRight, BackLeft, BackRight, PARK_TURN_POWER);
            } else {
                fns.rotate_counter_clockwise(FrontLeft, FrontRight, BackLeft, BackRight, PARK_TURN_POWER);
            }
            sleep(PARK_TURN_MS);
            fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, (int) SETTLE_MS);

            fns.strafe_right(FrontLeft, FrontRight, BackLeft, BackRight, PARK_POWER);
            sleep(PARK_STRAFE_MS);
            fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
        }

        // 6) Clean shutdown
        Shoot.setVelocity(0);
        Shoot.setPower(0);
        Intake.setPower(0);
        fns.stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
    }
}
