// This entire codes if at 13.7V batter
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

public class ftc_2025_functions extends LinearOpMode {
    // --------------- Constants --------------
    public double pidf_p = 85;//150
    public double pidf_f = 16.8;

    // Initialization
    public double init_gate_lift_pwr = -0.2;
    public int gate_closed_position = 85;    // resting closed position, a bit above the hard stop (0)
    public int gate_up_position  = 340;      // open position

    // Gate zeroing (tune on the robot)
    public double unjam_shooter_pwr = -0.3;
    public long unjam_shooter_ms = 150;
    public double unjam_intake_pwr = -0.6;
    public long unjam_intake_ms = 150;
    public double gate_home_pwr = -0.5;        // negative = down, toward the hard stop
    public long gate_home_min_ms = 150;        // let the gate start moving before stall checks
    public long gate_home_timeout_ms = 1000;   // never push longer than this

    public double near_shot_shooter_rpm = 2500;
    public double shoot_trigger_intake_pwr = 1;

    // Movement
    public double wheel_pwr = 1;
    // eden is the goat
    public double ball_pickup_intake_pwr = 1;
    public long auton_time_to_leave_near_shot_area = 650;

    // Anti-hang limits
    public double shooter_rpm_tolerance = 0.0075;     // within 0.75% of target counts as "at speed"
    public long shooter_wait_timeout_ms = 1500;     // give up waiting for flywheel after this
    public long gate_move_timeout_ms = 1500;        // give up waiting for gate after this
    public long lime_read_timeout_ms = 300;         // give up on a limelight reading after this
    public long max_aim_ms = 6000;                  // total time cap for one auto_aim call
    public double gate_move_power = 0.7;            // gate never runs faster than this

    // --------------- Shot table (near shots) --------------
    // Reported distance -> flywheel rpm to COMMAND (the final number, so no SHOOTER_SCALE on top).
    // "Reported distance" = what Limelight.getDistance() returns v (meters), NOT a tape measure:
    // calibrate against the Distance line in telemetry so any constant scale error cancels out.
    // Rules: same length, distances strictly ascending. Below the first entry / above the last
    // entry the rpm is held flat. These are SEEDED from the old formula; replace with measured values.
    // If the two arrays are not the same length, rpm_for_distance silently falls back to
    // near_shot_shooter_rpm, so keep the counts equal (and use "." not "," in the numbers).
    public double shot_scale=1.01;
    public double[] shot_table_dist_m = { 1.3, 1.35, 1.45, 1.5, 1.55, 1.60}; // (dist in meters, )
    // rpm values: previous table {2891, 2278, 2131, 2170, 2180, 2185} plus 300ish
    public double[] shot_table_rpm    = {2181*shot_scale, 2230*shot_scale, 2241*shot_scale, 2300*shot_scale, 2240*shot_scale, 2290*shot_scale};

    public double shot_rpm_trim = 0;         // D-pad up/down adds to this; applied on top of the table
    public double shot_rpm_hard_cap = 6000;  // never command more than this, whatever the table + trim say
    public double min_shot_dist_m = 1.3;    // never shoot closer than this (meters, reported distance)

    // Auto-aim distance scaling: correction power is multiplied by (dist / aim_ref_dist_m),
    // clamped between min and max. Closer than the reference -> gentler to avoid overshoot.
    public double aim_ref_dist_m = 3.0;
    public double aim_min_correction_scale = 0.4;
    public double aim_max_correction_scale = 2.0;

    // True when abort was requested (Start+Back) or the OpMode thread was interrupted (Stop)
    private boolean shouldStop() {
        return tele_red.abort || Thread.currentThread().isInterrupted();
    }

    // --------------- Functions --------------
    // Systems functions
    public double adjust_power(double curr_vol, Telemetry telemetry) {
        double power_adj;
        if (curr_vol >= 13) {
            power_adj = 0.9;
        } else if (curr_vol >= 12.5) {
            power_adj = 0.96;
        } else if (curr_vol >= 12.25) {
            power_adj = 1.02;
        } else if (curr_vol > 12) {
            power_adj = 1.06;
        } else {
            power_adj = 1.06;
        }
        telemetry.addData("Battery Voltage Sensed", curr_vol);
        telemetry.addData("Power Adjustment", power_adj);
        telemetry.update();
        return power_adj;
    }

    public void set_motor_orientations_PIDF_and_zero_power_behavior(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            DcMotorEx Shoot, DcMotor Intake, DcMotor Gate
    ) {
        // Orient motors
        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        FrontRight.setDirection(DcMotor.Direction.FORWARD);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);
        BackRight.setDirection(DcMotor.Direction.FORWARD);

        Shoot.setDirection(DcMotorEx.Direction.FORWARD);

        Intake.setDirection(DcMotor.Direction.FORWARD);
        Gate.setDirection(DcMotor.Direction.FORWARD);

        // Set motor zero power behavior
        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Shoot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Set shooter PIDF coefs
        Shoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shoot.setVelocityPIDFCoefficients(pidf_p, 0, 0, pidf_f);
    }

    // gate function (position-controlled, except while zeroing: gate moves between
    // gate_closed_position and gate_up_position (open)). Position 0 is the hard stop used for homing.
    public void lift_gate(boolean wait_till_completion, DcMotor Gate, DcMotor Intake) {
        Gate.setTargetPosition(gate_up_position);
        Gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Gate.setPower(gate_move_power);

        if (wait_till_completion) {
            long start = System.currentTimeMillis();
            while (gate_not_at_up_position(Gate)
                    && (System.currentTimeMillis() - start) < gate_move_timeout_ms
                    && !shouldStop()) {
                sleep(10);
            }
        }
    }
    private boolean gate_not_at_up_position(DcMotor Gate) {
        int pos = Gate.getCurrentPosition();
        return pos > (gate_up_position * 1.1) || pos < (gate_up_position - (gate_up_position * 0.1));
    }
    public boolean gate_at_open(DcMotor Gate) {
        return !gate_not_at_up_position(Gate);
    }
    public void close_gate(DcMotor Gate) {
        Gate.setTargetPosition(gate_closed_position);
        Gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Gate.setPower(gate_move_power);
    }
    // Unjam with the flywheel and intake, force the gate into the hard stop, then zero it
    public void zero_gate(DcMotor Gate, DcMotor Intake, DcMotorEx Shoot) {
        // 1. Short reverse pulse on the flywheel
        Shoot.setPower(unjam_shooter_pwr);
        sleep(unjam_shooter_ms);
        Shoot.setPower(0);

        // 2. Short reverse pulse on the intake
        Intake.setPower(unjam_intake_pwr);
        sleep(unjam_intake_ms);
        Intake.setPower(0);

        if (shouldStop()) return;

        // 3. Push the gate into the hard stop until it stops moving
        Gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Gate.setPower(gate_home_pwr);

        long start = System.currentTimeMillis();
        int last_pos = Gate.getCurrentPosition();
        while (System.currentTimeMillis() - start < gate_home_timeout_ms && !shouldStop()) {
            sleep(50);
            int pos = Gate.getCurrentPosition();
            boolean stalled = Math.abs(pos - last_pos) <= 2;
            if (stalled && System.currentTimeMillis() - start >= gate_home_min_ms) break;
            last_pos = pos;
        }
        Gate.setPower(0);
        if (shouldStop()) return;

        // 4. This spot = 0, then hold at the closed position
        Gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        close_gate(Gate);
    }

    // Movement Functions
    public void rotate_counter_clockwise(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        FrontLeft.setPower(-wh_pw);
        FrontRight.setPower(wh_pw);
        BackLeft.setPower(-wh_pw);
        BackRight.setPower(wh_pw);
    }
    public void rotate_clockwise(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        rotate_counter_clockwise(FrontLeft, FrontRight, BackLeft, BackRight, -wh_pw);
    }
    public void stop_drive(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            int post_sleep) {
        FrontLeft.setPower(0);
        FrontRight.setPower(0);
        BackLeft.setPower(0);
        BackRight.setPower(0);
        sleep(post_sleep);
    }
    public void move_forward(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        FrontLeft.setPower(wh_pw);
        FrontRight.setPower(wh_pw);
        BackLeft.setPower(wh_pw);
        BackRight.setPower(wh_pw);
    }
    public void move_back(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        move_forward(FrontLeft, FrontRight, BackLeft, BackRight, -wh_pw);
    }
    public void strafe_left(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        FrontLeft.setPower(-wh_pw);
        FrontRight.setPower(wh_pw);
        BackLeft.setPower(wh_pw);
        BackRight.setPower(-wh_pw);
    }
    public void strafe_right(
            DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            double wh_pw) {
        strafe_left(FrontLeft, FrontRight, BackLeft, BackRight, -wh_pw);
    }

    // Limelight
    public List<Double> get_lime_reading(Limelight limelight, Telemetry telemetry,
                                         boolean bypass_sanity_check) {
        /*
        Keep reading lime and take the average of up to 5 valid values.
        Gives up after lime_read_timeout_ms (was a 3,000,000-iteration spin loop) or on abort/Stop.
        In that case, computes the average of whatever readings were available.
        */
        int n_readings_needed = 5;
        List<Double> txs = new ArrayList<>();
        List<Double> tys = new ArrayList<>();
        List<Double> tas = new ArrayList<>();
        List<Double> final_values = new ArrayList<>();

        long deadline = System.currentTimeMillis() + lime_read_timeout_ms;
        while (txs.size() < n_readings_needed
                && System.currentTimeMillis() < deadline
                && !shouldStop()) {
            double[] reading = limelight.getAimReading();
            if (reading != null) {
                txs.add(reading[0]);
                tys.add(reading[1]);
                tas.add(reading[2]);
            }
        }

        if (!txs.isEmpty()) { // Has some readings, take average
            final_values.add(average(txs));
            final_values.add(average(tys));
            final_values.add(average(tas));
            telemetry.addData("Limelight X values:", average(txs));
        }

        if (!bypass_sanity_check && !shouldStop()) {
            boolean lime_reading_valid = check_lime_reading_is_valid(
                    final_values, txs, tys, tas, telemetry);
            if (!lime_reading_valid) {
                // Reading is not valid, attempt one more time but bypass sanity check
                final_values = get_lime_reading(limelight, telemetry, true);
            }
        }
        return final_values;
    }
    public boolean check_lime_reading_is_valid(
            List<Double> final_values, List<Double> txs,
            List<Double> tys, List<Double> tas, Telemetry telemetry) {
        double tolerance_thresh = 0.2; // 20% tolerance
        if (final_values.isEmpty()) {
            // empty list is always valid
            return true;
        } else {
            for (double value : txs) {
                if (Math.abs(value / final_values.get(0) - 1) > tolerance_thresh) {
                    return false;
                }
            }
            for (double value : tys) {
                if (Math.abs(value / final_values.get(1) - 1) > tolerance_thresh) {
                    return false;
                }
            }
            return true; // if neither x nor y checks triggers an error, return true
        }
    }

    public int is_near_2(Limelight limelight, Telemetry telemetry) {
        List<Double> bot_pos = get_lime_reading(limelight, telemetry, false);
        if (bot_pos.isEmpty()) {
            telemetry.addData("Near / Far check", "FAILED!");
            return -1; // return true because it doesn't matter as the bot can't aim anyway
        } else {
            telemetry.addData("Target Area %", bot_pos.get(2));
            if (bot_pos.get(2) > 0.6) {
                return 1;
            } else {
                return 0;
            }
        }
    }


    public static class AimResultPair {
        private final boolean success;
        private final long time_elapsed;

        public AimResultPair(boolean success, long time_elapsed) {
            this.success = success;
            this.time_elapsed = time_elapsed;
        }

        public boolean isSuccess() {
            return success;
        }

        public long getTimeElapsed() {
            return time_elapsed;
        }
    }

    // True if aim should give up: abort/Stop, or the whole aim has run too long
    private boolean aim_should_quit(long aim_start_ms) {
        return shouldStop() || (System.currentTimeMillis() - aim_start_ms) > max_aim_ms;
    }

    public AimResultPair auto_aim (
            Boolean is_blue, Boolean skip_y, DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
            Limelight limelight, Telemetry telemetry, Gamepad gamepad1) {
        // break beffxzzore aim
        stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
        sleep(10); // This proves to be necessary for aim to work

        long aim_start = System.currentTimeMillis();

        telemetry.addLine("Auto_aim started");
        double auto_aim_x_speed_booster = 1;
        double auto_aim_max_x_speed_booster = 2.0;
        double auto_aim_y_speed_booster = 1;
        double auto_aim_max_y_speed_booster = 2.0;
        double auto_aim_min_speed_booster = 0.3;
        int max_aim_steps = 40;
        int max_x_y_tries = 350;

        // Check if the shot is near or far
        int near_shot = 1;
        // Set targets and power/time needed for incremental adjustment
        double target_x = 0;
        double x_tol = 3.5; // This value has to be above 3 because post aim inertia drift is ~1-2 degrees
        double x_power = 0.4;
        long x_drive_time = 1;

        double target_y = -11.6;
        double y_tol = 0.15;
        double y_power = 0.2;
        long y_drive_time = 10;


        boolean aimed = false;
        double final_x = -99, final_y = -99;
        int fail_reason = 0;
        int aim_steps_taken = 0;
        long x_tries = 0;

        List<Double> limeReading;
        if (near_shot == -1) {
            fail_reason = 1;
            telemetry.addData("Cannot see April tag at all!", fail_reason);
        } else {
            telemetry.addLine("Entering Aiming");
            aimloop: while (!aimed) {
                if (aim_should_quit(aim_start)) {
                    fail_reason = 10;
                    telemetry.addData("Aim timed out / aborted", fail_reason);
                    break;
                }
                telemetry.addData("Aiming step", aim_steps_taken);

                limeReading = get_lime_reading(limelight, telemetry, false);
                if (limeReading.isEmpty()) {
                    fail_reason = 2;
                    telemetry.addData("Failed to read initial X", fail_reason);
                    break;
                }
                double curr_x = limeReading.get(0);
                double curr_x_diff = curr_x - target_x;

                // Scale correction strength by distance to target (near = gentler, far = stronger).
                double aim_dist = get_dist_safe(limelight, true);
                if (aim_dist <= 0) aim_dist = aim_ref_dist_m;
                double corr_scale = Math.max(aim_min_correction_scale,
                        Math.min(aim_dist / aim_ref_dist_m, aim_max_correction_scale));
                telemetry.addData("Aim distance / corr scale", "%.2f m / %.2f", aim_dist, corr_scale);

                x_tries = 0;
                while (Math.abs(curr_x_diff) > x_tol) {
                    if (curr_x_diff < -x_tol) {
                        double power_boost = Math.min(
                                Math.max(auto_aim_x_speed_booster * (-curr_x_diff/x_tol), auto_aim_min_speed_booster), auto_aim_max_x_speed_booster);
                        rotate_counter_clockwise(FrontLeft, FrontRight, BackLeft, BackRight, x_power * power_boost * corr_scale);
                        sleep(x_drive_time);
                        stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
                    } else {
                        double power_boost = Math.min(
                                Math.max(auto_aim_x_speed_booster * (curr_x_diff/x_tol), auto_aim_min_speed_booster), auto_aim_max_x_speed_booster);
                        rotate_clockwise(FrontLeft, FrontRight, BackLeft, BackRight, x_power * power_boost * corr_scale);
                        sleep(x_drive_time);
                        stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
                    }

                    limeReading = get_lime_reading(limelight, telemetry, false);
                    if (limeReading.isEmpty()) {
                        fail_reason = 3;
                        telemetry.addData("Failed to read X while turning", fail_reason);
                        break aimloop;
                    }
                    curr_x = limeReading.get(0);
                    curr_x_diff = curr_x - target_x;
                    x_tries++;
                    if (x_tries > max_x_y_tries) {
                        fail_reason = 4;
                        telemetry.addData("Reached max X tries", fail_reason);
                        break aimloop;
                    }
                    if (aim_should_quit(aim_start)) {
                        fail_reason = 10;
                        break aimloop;
                    }
                    if (gamepad1.backWasPressed()) {
                        break aimloop;
                    }
                }
                // Stop rotation given X is aimed
                stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);

                double curr_y;
                limeReading = get_lime_reading(limelight, telemetry, false);
                if (!skip_y) {
                    if (limeReading.isEmpty()) {
                        fail_reason = 5;
                        telemetry.addData("Failed to read initial Y", fail_reason);
                        break;
                    }
                    curr_y = limeReading.get(1);
                    double curr_y_diff = curr_y - target_y;
                    long y_tries = 0;

                    while (Math.abs(curr_y_diff) > y_tol) {
                        if (curr_y - target_y < -y_tol) {
                            double power_boost = Math.min(
                                    Math.max(auto_aim_y_speed_booster * (-curr_y_diff/y_tol), auto_aim_min_speed_booster), auto_aim_max_y_speed_booster);
                            move_back(FrontLeft, FrontRight, BackLeft, BackRight,
                                    y_power * power_boost * corr_scale);

                            sleep((long) (y_drive_time/power_boost));
                        } else {
                            double power_boost = Math.min(
                                    Math.max(auto_aim_y_speed_booster * (curr_y_diff/y_tol), auto_aim_min_speed_booster), auto_aim_max_y_speed_booster);
                            move_forward(FrontLeft, FrontRight, BackLeft, BackRight,
                                    y_power * power_boost * corr_scale);

                            sleep((long) (y_drive_time/power_boost));
                        }

                        limeReading = get_lime_reading(limelight, telemetry, false);
                        if (limeReading.isEmpty()) {
                            fail_reason = 6;
                            telemetry.addData("Failed to read Y while moving", fail_reason);
                            break aimloop;
                        }
                        curr_y = limeReading.get(1);
                        curr_y_diff = curr_y - target_y;
                        y_tries++;
                        if (y_tries > max_x_y_tries) {
                            fail_reason = 7;
                            telemetry.addData("Reached max Y tries", fail_reason);
                            break aimloop;
                        }
                        if (aim_should_quit(aim_start)) {
                            fail_reason = 10;
                            break aimloop;
                        }
                        if (gamepad1.backWasPressed()) {
                            break aimloop;
                        }
                    }
                    // stop y-direction movements once aimed
                    stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
                }

                // check if aimed
                limeReading = get_lime_reading(limelight, telemetry, false);
                if (limeReading.isEmpty()) {
                    fail_reason = 8;
                    telemetry.addData("Cannot read April Tag in final check", fail_reason);
                    break;
                }
                curr_x = limeReading.get(0);
                curr_y = limeReading.get(1);
                if (!skip_y && Math.abs(curr_x - target_x) <= x_tol && Math.abs(curr_y - target_y) <= y_tol) {
                    aimed = true;
                } else if (skip_y && Math.abs(curr_x - target_x) <= x_tol) {
                    aimed = true;
                }
                final_x = curr_x;
                final_y = curr_y;
                aim_steps_taken++;
                if (aim_steps_taken > max_aim_steps) {
                    fail_reason = 9;
                    telemetry.addData("Reached max aim steps", fail_reason);
                    break;
                }
                if (gamepad1.backWasPressed()) {
                    break;
                }
            }
            // If breaking out of aimloop, stop bot:
            stop_drive(FrontLeft, FrontRight, BackLeft, BackRight, 0);
        }

        if (!aimed) {
            telemetry.addData("Auto Aim [FINAL CHECK]", "Failed... ");
            telemetry.addData("Fail Reason", fail_reason);
            telemetry.addData("Aim Steps Taken", aim_steps_taken);
            telemetry.addData("X Tries", x_tries);

            telemetry.addData("Target X", target_x);
            telemetry.addData("X Tolerance", x_tol);
            telemetry.addData("Final X", final_x);

            telemetry.addData("Target Y", target_y);
            telemetry.addData("Y Tolerance", y_tol);
            telemetry.addData("Final Y", final_y);
        } else {
            telemetry.addData("Auto Aim [FINAL CHECK]", "Success!");
        }
        telemetry.addData("Aim Steps Taken", aim_steps_taken);
        telemetry.addData("X Tries", x_tries);

        telemetry.addData("Target X", target_x);
        telemetry.addData("X Tolerance", x_tol);
        telemetry.addData("Final X", final_x);

        telemetry.addData("Target Y", target_y);
        telemetry.addData("Y Tolerance", y_tol);
        telemetry.addData("Final Y", final_y);

        telemetry.update();

        long time_elapsed = System.currentTimeMillis() - aim_start;
        return new AimResultPair(aimed, time_elapsed);
    }

    // Helper Functions
    public double average(List<Double> xs) {
        double running_sum = 0;
        for (double value : xs) {
            running_sum += value;
        }
        return running_sum / xs.size();
    }
    public double convert_rpm_to_tps(double rpm) {
        int ticks_per_round = 28;
        return rpm * ticks_per_round / 60;
    }
    public double convert_tps_to_rpm(double tps) {
        int ticks_per_round = 28;
        return tps / ticks_per_round * 60;
    }

    // Shoot functions

    /**
     * Flywheel rpm to command for a near shot at the given reported distance (meters).
     * Linear interpolation between the rows of shot_table_dist_m / shot_table_rpm, held flat outside
     * the table, then + shot_rpm_trim, then capped at shot_rpm_hard_cap.
     */
    public double rpm_for_distance(double dist_m) {
        int n = shot_table_dist_m.length;
        double rpm;
        if (n == 0 || shot_table_rpm.length != n) {
            rpm = near_shot_shooter_rpm;                  // broken table: fall back to the base rpm
        } else if (dist_m <= shot_table_dist_m[0]) {
            rpm = shot_table_rpm[0];
        } else if (dist_m >= shot_table_dist_m[n - 1]) {
            rpm = shot_table_rpm[n - 1];
        } else {
            rpm = shot_table_rpm[n - 1];
            for (int i = 1; i < n; i++) {
                if (dist_m <= shot_table_dist_m[i]) {
                    double t = (dist_m - shot_table_dist_m[i - 1])
                            / (shot_table_dist_m[i] - shot_table_dist_m[i - 1]);
                    rpm = shot_table_rpm[i - 1] + t * (shot_table_rpm[i] - shot_table_rpm[i - 1]);
                    break;
                }
            }
        }
        return Math.min(rpm + shot_rpm_trim, shot_rpm_hard_cap);
    }

    public void set_shooter_speed(
            double rpm, boolean wait_till_reach_tgt_rpm, DcMotorEx Shoot, Telemetry telemetry, Gamepad gamepad1) {
        double tps = convert_rpm_to_tps(rpm);
        Shoot.setVelocity(tps);

        if (wait_till_reach_tgt_rpm) {
            wait_till_shooter_reach_tgt_rpm(rpm, Shoot, telemetry, gamepad1);
        }
    }
    public void wait_till_shooter_reach_tgt_rpm (
            double rpm, DcMotorEx Shoot, Telemetry telemetry,
            Gamepad gamepad1) {
        double tps = convert_rpm_to_tps(rpm);
        if (tps <= 0) return;   // nothing to wait for (also avoids divide by zero)

        long start = System.currentTimeMillis();
        double shooter_act_vel = Shoot.getVelocity();
        // Was a 1% window with no timeout. Now 3% (tunable) with a hard time cap.
        while (Math.abs(shooter_act_vel / tps - 1) > shooter_rpm_tolerance
                && (System.currentTimeMillis() - start) < shooter_wait_timeout_ms
                && !shouldStop()) {
            sleep(20);
            shooter_act_vel = Shoot.getVelocity();
            telemetry.addData("Shooter want speed (rpm)", rpm);
            telemetry.addData("Shooter actual speed (rpm)", convert_tps_to_rpm(shooter_act_vel));
            telemetry.update();
            if (gamepad1.backWasPressed()) {
                break;
            }
        }
    }
    public void make_near_shot(double power_adj, boolean open_gate_before, boolean close_gate_after,
                               DcMotor Intake, DcMotor Gate) {
        if (open_gate_before) {
            lift_gate(true, Gate, Intake);
        }
        if (shouldStop()) {
            Intake.setPower(0);
            return;
        }
        // shoot
        Intake.setPower(shoot_trigger_intake_pwr * power_adj);
        sleep(500);
        Intake.setPower(0);

        // close gate
        if (close_gate_after) {
            sleep(60); // sleep to be safe no ball is being pushed by intake
            close_gate(Gate);
        }
    }

    public void power_down_shooter(DcMotorEx Shoot) {
        Shoot.setPower(0);
    }

    /**
     * Get distance by limelight and guard against invalid readings.
     *
     * @param limelight Limelight class object
     * @param near_shot Boolean on whether you're attempting a near shot
     * @return a double value that is the distance from target in meters
     */
    public double get_dist_safe(Limelight limelight, Boolean near_shot) {
        double near_default_value = 1;
        double far_default_value = 3;
        int max_n_readings = 10;
        double min_valid_dist = 0.5;

        double dist = 0;
        int n_readings = 0;
        while (dist < min_valid_dist) {
            dist = limelight.getDistance();
            n_readings++;
            if (n_readings > max_n_readings) {
                break;
            }
        }
        if (dist < min_valid_dist) {
            if (near_shot) {
                dist = near_default_value;
            } else {
                dist = far_default_value;
            }
        }
        return dist;
    }


    @Override
    public void runOpMode() throws InterruptedException {    }
}