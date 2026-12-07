package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.api.Paths.*;

import com.pedropathing.paths.Path;
import java.util.Arrays;
import java.util.List;


@TeleOp(name = "2025-retrofit", group = "TeleOp")
public class tele_red extends LinearOpMode {
    ftc_2025_functions ftc_fns = new ftc_2025_functions();
    private ElapsedTime zeroGateTimer = new ElapsedTime();

    // Private variables
    double shoot_trigger = 0;
    double spitout_trigger = 0;
    boolean intake_toggle = false;
    boolean shoot_toggle = false;
    boolean gate_zeroed = false;

    // Pedro pathing
    private Follower follower;
    private  final PoseFactory p = PoseFactory.radians();
    public static Pose startPose;
    private boolean automatedDrive;
    private long depolStart=0;
    static final long DEPOL_SPINUP_TIME=3000;
    private boolean depollinate = false;


    public Limelight lime;
    public Path parkingPath() {
        Pose currentPose = follower.pose();
        Pose targetPose = new Pose(45.15, 85.64, Math.toRadians(90));

        return Paths.line(currentPose, targetPose)
                .linear(currentPose.heading(), Math.toRadians(90), 0.8);
    }

    @Override
    public void runOpMode()  {
        // Define Devices
        DcMotor FrontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor FrontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor BackLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor BackRight = hardwareMap.get(DcMotor.class, "RBmotor");
        DcMotorEx Shoot = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotor Intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor Gate = hardwareMap.get(DcMotor.class, "transfer");
        Servo depollinator= hardwareMap.get(Servo.class, "depop");;
        VoltageSensor ControlHub_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        lime = new Limelight( hardwareMap, 6) ;

        List<DcMotor> allMotors = Arrays.asList(
                FrontLeft, FrontRight, BackLeft, BackRight
        );
        allMotors.forEach(motor -> {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        });

        ftc_fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                FrontLeft, FrontRight, BackLeft, BackRight,
                Shoot, Intake, Gate
        );

        // Set up telemetry
        telemetry.setMsTransmissionInterval(3);

        // adjust power based on voltage
        double curr_vol = ControlHub_VoltageSensor.getVoltage();
        double power_adj = ftc_fns.adjust_power(curr_vol, telemetry);

        follower = Constants.create(hardwareMap);
        follower.setPose(
                startPose == null ? p.of(120.5, 131.685, Math.toRadians(0)) : startPose);
        follower.update();
        waitForStart();

        // Initial gate zeroing (in case auton stopped at a point where gate is down)
        //Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //Gate.setPower(ftc_fns.init_gate_lift_pwr * power_adj);
        //zeroGateTimer.reset();
        follower.manual();
        while (opModeIsActive()) {
            telemetry.addData("Gate", "pos %d / tgt %d / pwr %.2f / %s / %s",
                    Gate.getCurrentPosition(), Gate.getTargetPosition(), Gate.getPower(),
                    Gate.getMode(), Gate.getDirection());
            telemetry.update();
            follower.update();
            if(gamepad1.yWasPressed()){
                depollinate=!depollinate;
            }
            if(depollinate){
                depollinator.setPosition(0.5);
                depolStart = System.currentTimeMillis();
                depollinate=false;
            }

            if((System.currentTimeMillis()-depolStart)>DEPOL_SPINUP_TIME){
                depollinator.setPosition(0.0);
                depolStart=0;
            }

            // Initial gate zeroing (in case auton stopped at a point where gate is down)
            if (!gate_zeroed) {
                if (zeroGateTimer.milliseconds() >= 1500) {
                    ftc_fns.zero_gate(Gate);

                    gate_zeroed = true;
                }
            }

            if (!automatedDrive) {
                follower.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x * 1.2, // Strafe correction
                        -gamepad1.right_stick_x

                );
            }

            if (gamepad1.dpad_left) { // rezero heading for field centric driving
                Pose currentPose = follower.pose();
                // Set current position to current X/Y but 0 Rotation
                follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
            }

            // Intake motion
            spitout_trigger = gamepad1.left_trigger;
            shoot_trigger = gamepad1.right_trigger;

            // Left trigger to backspin intake
            if (spitout_trigger > 0) {
                Intake.setPower(-spitout_trigger);
                sleep(100);
                Intake.setPower(0);
            }

            // right trigger to manually shoot when aiming doesn't work
            if (shoot_trigger > 0) {
                if (Gate.getCurrentPosition() > 50) {
                    ftc_fns.lift_gate(true, Gate, Intake);
                }
                Intake.setPower(ftc_fns.shoot_trigger_intake_pwr);
                sleep(600);
                Intake.setPower(0);
                sleep(50); // wait till intake stops spinning and balls all leave
                ftc_fns.close_gate(Gate);
            }

            // Left toggle to spin up/down shooter
            if (gamepad1.leftBumperWasPressed()) {
                shoot_toggle = ! shoot_toggle;
                if (Shoot.getVelocity() > ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * 0.8)
                        ) {
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                    shoot_toggle = false;
                }
                if (shoot_toggle) { // speed up shooter wheel to near shot rpm
                    ftc_fns.set_shooter_speed(
                            ftc_fns.near_shot_shooter_rpm, true, Shoot,telemetry, gamepad1);
                } else { // stop shooter wheel
                    ftc_fns.set_shooter_speed(
                            0, false, Shoot, telemetry, gamepad1);
                }
            }
            // Right toggle to spin up/down intake
            if (gamepad1.rightBumperWasPressed()) {
                intake_toggle = ! intake_toggle;
                if (Intake.getPower() < 0.3) {
                    intake_toggle = true;
                }
                if (intake_toggle) {
                    if (Gate.getCurrentPosition() > 100) {
                        // pass
                    } else {
                        Intake.setPower(ftc_fns.ball_pickup_intake_pwr * power_adj);
                    }
                } else {
                    Intake.setPower(0.2);
                }
            }



            // Manually zero gate
            if (gamepad1.xWasPressed()) {
                Gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                Gate.setDirection(DcMotor.Direction.FORWARD);
                Gate.setPower(ftc_fns.init_gate_lift_pwr * power_adj);
                sleep(1500);
                ftc_fns.zero_gate(Gate);
                ftc_fns.close_gate(Gate);
            }

            // Gate DOWN
            if (gamepad1.dpadDownWasPressed()) {
                ftc_fns.near_shot_shooter_rpm -= 50;
                ftc_fns.far_shot_shooter_rpm -= 50;
                telemetry.addData("near shot shooter rpm", ftc_fns.near_shot_shooter_rpm);
                telemetry.addData("far shot shooter rpm", ftc_fns.far_shot_shooter_rpm);
                telemetry.update();
                // ftc_fns.close_gate(Gate);
            } else if (gamepad1.dpadUpWasPressed()) {
                ftc_fns.near_shot_shooter_rpm += 50;
                ftc_fns.far_shot_shooter_rpm += 50;
                telemetry.addData("near shot shooter rpm", ftc_fns.near_shot_shooter_rpm);
                telemetry.addData("far shot shooter rpm", ftc_fns.far_shot_shooter_rpm);
                telemetry.update();

                // ftc_fns.lift_gate(true, Gate, Intake);
            }

            // Shooting
            if (gamepad1.aWasPressed() ) {
                Intake.setPower(0);
                int near_shot = 1;

                    telemetry.addData("Near Shot 1:", near_shot);

                    if (Gate.getCurrentPosition()>100) {
                        // close gate if not already, to prevent balls from accidentally being
                        // shot out when shooter is spinning up/down
                        ftc_fns.close_gate(Gate);
                    }

                        ftc_2025_functions.AimResultPair result_pair = ftc_fns.auto_aim(
                                false, true, FrontLeft, FrontRight, BackLeft, BackRight,
                                lime, telemetry, gamepad1);
                        boolean aimed = result_pair.isSuccess();

                        if (aimed) {
                            double dist = ftc_fns.get_dist_safe(lime, true);
                            telemetry.addData("Near shot aim succeeded - distance", dist);
                            ftc_fns.set_shooter_speed(
                                    ftc_fns.near_shot_shooter_rpm * 0.7 * dist / (Math.sqrt(dist - 0.5)),
                                    true, Shoot, telemetry, gamepad1);
                            ftc_fns.make_near_shot(power_adj, true, true, Intake, Gate);
                            // Slow down shooter but not to 0
                            Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p/4, 0, 0, ftc_fns.pidf_f/4);
                            Shoot.setPower(0.4);
                            Shoot.setVelocityPIDFCoefficients(ftc_fns.pidf_p, 0, 0, ftc_fns.pidf_f);
//                            ftc_fns.power_down_shooter(Shoot);
                        }



                // Uncomment next line to see above telemetry data. Comment out by default
                // to allow message from auto_aim() to remain on telemetry.
//                telemetry.update();
            }

            // Automated PathFollowing
            if (gamepad1.dpadRightWasPressed()) {
                follower.follow(parkingPath());
                automatedDrive = true;
            }

            // Stop automated following if the follower is done, or if X is pressed
            if (automatedDrive && (gamepad1.backWasPressed() || !follower.isBusy())) {
                follower.manual();
                automatedDrive = false;
            }

//             Monitoring (comment out for message from auto_aim() to remain on telemetry)
//            telemetry.addData("Left shooter speed", ShootLeft.getVelocity());
//            telemetry.addData("Right shooter speed", ShootRight.getVelocity());
//            double dist = lime.getDistance();
//            telemetry.addData("Distance", dist);
//            telemetry.addData("position", follower.getPose());
//            telemetry.update();
        }
    }
}