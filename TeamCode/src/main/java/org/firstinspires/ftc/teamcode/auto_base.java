package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;


public abstract class auto_base extends LinearOpMode {
    ftc_2025_functions fns = new ftc_2025_functions();

    // ---- Route, in inches from the start spot (+x forward, +y left) ----
    // The robot shoots from the start spot first, then drives:
    // backwards a bit -> right a bit -> backwards again -> backwards -> right -> backwards again.
    // Adjust these during init with gamepad1 (see tuneDuringInit): dpad up/down picks a value,
    // dpad left/right changes it. These are only the starting defaults.
    static double BACK_1_IN = 12;   // backwards after the shot
    static double LEFT_IN = 38;   // then right (-y)
    static double BACK_2_IN = 24;   // then backwards again
    static double LEFT_2_IN = 12;   // backwards distance before going right
    static double BACK_3_IN = 12;   // right distance (-y)
    static double FORWARD_IN = 33;   // backwards distance after going right (-x)


    // ---- Shot: uses the same tuned values as the A button in tele_base ----
    // Feed time, reverse pulse, recovery boost and gate hold are read straight from tele_base
    // (tele_base.AUTO_FEED_MS, REVERSE_MS, RECOVERY_BOOST, GATE_HOLD_POWER, ...),
    // so retuning them in tele_base retunes auto too.
    static double SHOT_RPM_OFFSET = 50.0;   // tele autoShoot: table rpm minus 50
    static boolean SHOOT_IF_AIM_FAILS = true;   // false = skip the shot like teleop does

    // ---- Other tunables ----
    static double DRIVE_SPEED = 0.6;       // also adjustable during init
    static double DEPOL_RETRACTED = 0.1;
    static long SETTLE_MS = 200;
    static long MOVE_TIMEOUT_MS = 4000;
    static long SPINUP_TIMEOUT_MS = 2000;

    private Follower follower;
    private TelemetryCsv csv;
    private DcMotor[] drive;
    private DcMotorEx shoot;
    private DcMotor intake, gate;
    private Limelight lime;
    private String aimStatus = "not run";

    // Stacking recovery boost state (same logic as tele_base)
    private int boostCount = 0;
    private boolean boostArmed = false;

    // Gate hold state (same logic as tele_base): gate target is re-asserted every loop
    private boolean gateHold = false;
    private int gateHoldTarget = 0;

    /**
     * true = blue alliance, false = red.
     */
    protected abstract boolean isBlue();

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "RBmotor");
        drive = new DcMotor[]{frontLeft, frontRight, backLeft, backRight};
        shoot = DualShooter.create(hardwareMap);   // outtake + outtake2
        intake = hardwareMap.get(DcMotor.class, "intake");
        gate = hardwareMap.get(DcMotor.class, "transfer");
        Servo depol1 = hardwareMap.get(Servo.class, "depop");
        Servo depol2 = hardwareMap.get(Servo.class, "depop2");
        VoltageSensor battery = hardwareMap.get(VoltageSensor.class, "Control Hub");

        lime = new Limelight(hardwareMap, 0);
        lime.setAlliance(isBlue() ? 1 : 2);

        for (DcMotor m : drive) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                frontLeft, frontRight, backLeft, backRight, shoot, intake, gate);
        follower = Constants.create(hardwareMap);   // created last so Pedro's motor directions apply

        // Feeding now runs at full power like teleop's auto-feed, so the result isn't stored
        fns.adjust_power(battery.getVoltage(), telemetry);

        tuneDuringInit();   // adjust the route with gamepad1 until Start is pressed
        if (isStopRequested()) return;

        csv = new TelemetryCsv(this, "auto_base", follower, lime);
        csv.start();

        fns.zero_gate(gate, intake, shoot);   // unjam, push into the hard stop, zero
        closeGate();   // start holding the gate closed (same as teleop's gate hold)
        depol1.setPosition(DEPOL_RETRACTED);
        depol2.setPosition(DEPOL_RETRACTED);

        // Built after start so Dashboard edits made during init are picked up
        Pose start = new Pose(0, 0, 0);
        Pose back1 = new Pose(-BACK_1_IN, 0, 0);                        // backwards = -x
        Pose left = new Pose(-BACK_1_IN, -LEFT_IN, 0);                 // right = -y
        Pose back2 = new Pose(-BACK_1_IN - BACK_2_IN, -LEFT_IN, 0);     // backwards again
        Pose left2 = new Pose(-BACK_1_IN - BACK_2_IN - LEFT_2_IN, -LEFT_IN, 0);                        // backwards = -x
        Pose back3 = new Pose(-BACK_1_IN - BACK_2_IN - LEFT_2_IN, -LEFT_IN - BACK_3_IN, 0);             // right = -y
        Pose left3 = new Pose(-BACK_1_IN - BACK_2_IN - LEFT_2_IN, -LEFT_IN - BACK_3_IN, 0);             // hold right position
        Pose fwd = new Pose(-BACK_1_IN - BACK_2_IN - LEFT_2_IN - FORWARD_IN, -LEFT_IN - BACK_3_IN, 0); // backwards again = -x

        follower.setPose(start);
        follower.update();

        // 1) Auto aim and shoot all 4 right from the start spot, before any driving
        aimAndShoot(start);
        turnTo(start);   // face the starting direction again
        shoot.setVelocity(0);
        shoot.setPower(0);

        // 2) Backwards
        moveTo(start, back1);

        // 3) Right
        moveTo(back1, left);


        // 4) Backwards again
        moveTo(left, back2);

        // 5) Backwards
        moveTo(back2, left2);

        // 6) Right
        moveTo(left2, back3);

        // 7) Settle at right position
        moveTo(back3, left3);

        // 8) Backwards again (park)
        moveTo(left3, fwd);

        // Hold the parking spot until auto ends
        while (opModeIsActive()) {
            tick();
            telemetry.addData("Aim", aimStatus);
            telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", follower.pose().x(),
                    follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        follower.stop();
        intake.setPower(0);
        shoot.setPower(0);
        csv.close();
    }

    // ---- Init tuning (gamepad1, no extra libraries) ----

    /**
     * - Runs during init until Start is pressed.
     * - Dpad up/down: choose a value. Dpad left/right: lower/raise it.
     * - Hold left bumper for 5x bigger steps.
     */
    private void tuneDuringInit() {
        String[] names = {"Back 1 (in)", "Left (in)", "Back 2 (in)", "Left 2 (in)", "Back 3 (in)", "Forward (in)", "Drive speed"};
        int sel = 0;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        while (!isStarted() && !isStopRequested()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (up && !lastUp) sel = (sel + names.length - 1) % names.length;
            if (down && !lastDown) sel = (sel + 1) % names.length;

            int dir = 0;
            if (right && !lastRight) dir = 1;
            if (left && !lastLeft) dir = -1;
            if (dir != 0) {
                double mult = gamepad1.left_bumper ? 5 : 1;
                switch (sel) {
                    case 0:
                        BACK_1_IN = Math.max(0, BACK_1_IN + dir * 1.0 * mult);
                        break;
                    case 1:
                        LEFT_IN = Math.max(0, LEFT_IN + dir * 1.0 * mult);
                        break;
                    case 2:
                        BACK_2_IN = Math.max(0, BACK_2_IN + dir * 1.0 * mult);
                        break;
                    case 3:
                        LEFT_2_IN = Math.max(0, LEFT_2_IN + dir * 1.0 * mult);
                        break;
                    case 4:
                        BACK_3_IN = Math.max(0, BACK_3_IN + dir * 1.0 * mult);
                        break;
                    case 5:
                        FORWARD_IN = Math.max(0, FORWARD_IN + dir * 1.0 * mult);
                        break;
                    case 6:
                        DRIVE_SPEED = Math.min(1.0, Math.max(0.1, DRIVE_SPEED + dir * 0.05 * mult));
                        break;
                }
            }
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;

            double[] vals = {BACK_1_IN, LEFT_IN, BACK_2_IN, LEFT_2_IN, BACK_3_IN, FORWARD_IN, DRIVE_SPEED};
            telemetry.addLine("Ready. 4 preloaded, gate closed.");
            telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
            telemetry.addLine("Dpad up/down = select, left/right = change (LB = x5)");
            for (int i = 0; i < names.length; i++) {
                telemetry.addData((i == sel ? "> " : "  ") + names[i], "%.2f", vals[i]);
            }
            telemetry.update();
        }
    }

    // ---- Loop helper ----

    /**
     * One loop step: Pedro update plus the gate hold. Use in every wait loop.
     */
    private void tick() {
        follower.update();
        enforceGate();
    }

    // ---- Movement helpers (all keep tick() running) ----

    /**
     * Follow a straight line, then keep holding the end point.
     */
    private void moveTo(Pose from, Pose to) {
        if (!opModeIsActive()) return;
        if (Math.hypot(to.x() - from.x(), to.y() - from.y()) >= 1) {
            Path path = Paths.line(from, to)
                    .constant(to.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(DRIVE_SPEED));
            follower.follow(path);
            ElapsedTime timer = new ElapsedTime();
            do {
                tick();
            } while (opModeIsActive() && follower.isBusy()
                    && timer.milliseconds() < MOVE_TIMEOUT_MS);
        }
        follower.hold(to);
        holdFor(SETTLE_MS);
    }

    private void turnTo(Pose target) {
        follower.hold(target);
        ElapsedTime timer = new ElapsedTime();
        double error;
        do {
            tick();
            double diff = target.heading() - follower.pose().heading();
            error = Math.abs(Math.atan2(Math.sin(diff), Math.cos(diff)));
        } while (opModeIsActive() && error > Math.toRadians(2)
                && timer.milliseconds() < MOVE_TIMEOUT_MS);
        holdFor(SETTLE_MS);
    }

    /**
     * Wait while actively holding position (use instead of sleep).
     */
    private void holdFor(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            tick();
        }
    }

    // ---- Vision and shooting (mirrors tele_base.autoShoot) ----

    private void aimAndShoot(Pose spot) {
        if (!opModeIsActive()) return;
        csv.event("aim and shoot start");
        intake.setPower(0);

        // Release Pedro's hold the same way teleop does, then run the teleop auto aim
        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
        ftc_2025_functions.AimResultPair result = fns.auto_aim(
                isBlue(), true, drive[0], drive[1], drive[2], drive[3],
                lime, telemetry, gamepad1);
        boolean aimed = result.isSuccess();
        aimStatus = aimed ? "OK" : "FAILED, tags seen: " + lime.getTagCount();
        csv.state = "aim " + aimStatus;
        csv.event("aim finished");
        follower.update();

        // Keep the aimed heading, but return to the spot if aiming or a push moved us
        follower.hold(new Pose(spot.x(), spot.y(), follower.pose().heading()));
        holdFor(SETTLE_MS);

        if (!aimed && !SHOOT_IF_AIM_FAILS) return;

        double dist = fns.get_dist_safe(lime, true);
        double shotRpm = Math.max(0, fns.rpm_for_distance(dist) - SHOT_RPM_OFFSET);
        csv.state = "aim " + aimStatus + " shotDist=" + dist + " shotRpm=" + shotRpm;
        telemetry.addData("Aim", aimStatus);
        telemetry.addData("Shot dist / rpm", "%.2f / %.0f", dist, shotRpm);
        telemetry.update();

        // reversePulse();   // brief reverse right before shooting, like teleop
        fns.set_shooter_speed(shotRpm, true, shoot, telemetry, gamepad1);

        // Make sure the flywheel is up to speed before the gate opens
        double targetTps = fns.convert_rpm_to_tps(shotRpm);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && shoot.getVelocity() < 0.95 * targetTps
                && timer.milliseconds() < SPINUP_TIMEOUT_MS) {
            tick();
        }

        feedAllBalls(shotRpm);
    }

    /**
     * Brief reverse of flywheel and intake right before shooting.
     */
    private void reversePulse() {
        // Let a spinning flywheel coast down first so it isn't slammed into reverse
        shoot.setVelocity(0);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && Math.abs(shoot.getVelocity()) > 100
                && t.milliseconds() < tele_base.REVERSE_SETTLE_MS) {
            tick();
        }
        shoot.setPower(0);
        shoot.setDirection(DcMotorSimple.Direction.REVERSE);
        shoot.setPower(tele_base.REVERSE_SHOOT_POWER);
        intake.setPower(-tele_base.REVERSE_INTAKE_POWER);
        t.reset();
        while (opModeIsActive() && t.milliseconds() < tele_base.REVERSE_MS) {
            tick();
        }
        shoot.setPower(0);
        shoot.setVelocity(0);
        shoot.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setPower(0);
    }

    /**
     * - Auto shot ending. The gate stays closed through the reverse pulse and spin-up.
     * - Then: gate open -> run intake (and transfer) continuously for AUTO_FEED_MS (with stacking boost)
     * - -> stop flywheel -> close gate.
     */
    private void feedAllBalls(double baseRpm) {
        boostCount = 0;
        boostArmed = false;

        openGate();
        waitForGate();

        double feedPower = 1.0;   // maximum intake power while auto-feeding, same as teleop
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < tele_base.AUTO_FEED_MS) {
            intake.setPower(feedPower);
            tick();
            stackBoost(baseRpm);
        }

        // Time is up: stop the flywheel (and intake) first, then close the gate
        shoot.setVelocity(0);
        shoot.setPower(0);
        intake.setPower(0);
        boostCount = 0;
        boostArmed = false;
        closeGate();
        waitForGate();
    }

    /**
     * One step of the stacking boost logic. Call every loop while balls are being fed.
     */
    private void stackBoost(double baseRpm) {
        double curRpm = baseRpm * (1 + (tele_base.RECOVERY_BOOST - 1) * boostCount);
        double curTps = fns.convert_rpm_to_tps(curRpm);
        double vel = shoot.getVelocity();
        if (boostArmed) {
            if (vel < tele_base.DIP_FRACTION * curTps && boostCount < tele_base.MAX_BOOST_STEPS) {
                boostCount++;
                fns.set_shooter_speed(baseRpm * (1 + (tele_base.RECOVERY_BOOST - 1) * boostCount),
                        false, shoot, telemetry, gamepad1);
                boostArmed = false;
            }
        } else if (vel >= tele_base.RECOVER_FRACTION * curTps) {
            boostArmed = true;   // only start watching for a dip once the flywheel is up to speed
        }
    }

    // ---- Gate (same hold logic as tele_base) ----

    /**
     * Open the gate and remember its target so it can be held there.
     */
    private void openGate() {
        fns.lift_gate(false, gate, intake);
        captureGateTarget();
    }

    /**
     * Close the gate and remember its target so it can be held there.
     */
    private void closeGate() {
        fns.close_gate(gate);
        captureGateTarget();
    }

    private void captureGateTarget() {
        gateHoldTarget = gate.getTargetPosition();
        gateHold = true;
    }

    /**
     * Called every loop: keeps the gate driving to its commanded position at hold power.
     */
    private void enforceGate() {
        if (!gateHold) return;
        if (gate.getTargetPosition() != gateHoldTarget) gate.setTargetPosition(gateHoldTarget);
        if (gate.getMode() != DcMotor.RunMode.RUN_TO_POSITION)
            gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (Math.abs(gate.getPower() - tele_base.GATE_HOLD_POWER) > 0.001)
            gate.setPower(tele_base.GATE_HOLD_POWER);
    }

    /**
     * Waits for a RUN_TO_POSITION gate move to finish (or time out).
     */
    private void waitForGate() {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && gate.isBusy() && t.milliseconds() < tele_base.GATE_MOVE_TIMEOUT_MS) {
            follower.update();
        }
    }
}