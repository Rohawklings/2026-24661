package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;
import java.util.List;


public abstract class tele_base extends LinearOpMode {
    ftc_2025_functions ftc_fns = new ftc_2025_functions();

    protected abstract boolean startBlue();

    public static volatile boolean abort = false;
    private volatile boolean abortRequested = false;

    public double max_drive_power = 0.70001;
    static final double SHOOTER_SCALE = 0.85;

    // Recovery boost: each time a ball drops the flywheel speed, the target rpm goes up another step.
    static final double RECOVERY_BOOST   = 1.04;   // +4% of base rpm per ball fired (stacks)
    static final int    MAX_BOOST_STEPS  = 4;      // never stack more than this many steps
    static final double DIP_FRACTION     = 0.95;   // below this fraction of the current target = a ball just fired
    static final double RECOVER_FRACTION = 0.98;   // back above this = ready to detect the next ball
    private int boostCount = 0;
    private boolean boostArmed = false;

    // A-button auto-shot: pre-shot reverse pulse and feeding
    static final boolean CUSTOM_AUTO_FEED = true;   // false = go back to make_near_shot
    static final long    AUTO_FEED_MS     = 1500;    // flywheel + intake run time so all 4 shoot
    static final long    REVERSE_MS       = 1000;   // reverse flywheel + intake right before shooting
    static final long    REVERSE_SETTLE_MS = 500;   // max wait for a spinning flywheel to coast down first
    static final double  REVERSE_SHOOT_POWER  = 0.3;
    static final double  REVERSE_INTAKE_POWER = 0.3;

    static final double INTAKE_IDLE_POWER = 0.0;

    double shoot_trigger = 0;
    double spitout_trigger = 0;
    boolean shoot_toggle = false;
    boolean gate_zeroed = false;
    private boolean intakeHeldPrev = false;

    // Right trigger gate toggle
    private boolean gateToggleOpen = false;   // true = gate commanded open, false = locked closed
    private boolean gateTriggerPrev = false;
    static final double TRIGGER_DEADBAND = 0.05;

    private int manualZeroState = 0;
    static final long GATE_MOVE_TIMEOUT_MS = 1500;

    // Gate hold: the gate's target is re-asserted every loop at this power, so pollen can't push it aside.
    // If the gate motor gets hot or draws too much current, lower this (try 0.7).
    static final double GATE_HOLD_POWER = 1.0;
    private boolean gateHold = false;
    private int gateHoldTarget = 0;
    public boolean BLUE=false;

    private Follower follower;
    private  final PoseFactory p = PoseFactory.radians();
    public static Pose startPose;
    private boolean automatedDrive;
    private boolean depol=false;

    // Position hold: with the sticks released, odometry holds the spot and pushes back if bumped.
    private boolean positionHold = true;   // right stick button toggles
    private boolean holding = false;
    static final double STICK_DEADBAND = 0.05;
    static final double HOLD_SETTLE_MS = 250;   // coast time after letting go before the spot is saved
    private ElapsedTime stickIdleTimer = new ElapsedTime();

    // Field-centric reversal: true = heading offset by 180 deg. Toggle with left stick button.
    private boolean reversedField = false;

    // Field-forward direction. Set to the robot's heading each time field-centric is switched on.
    private double fieldForwardOffset = 0;

    // Robot-centric by default. Press X+Y+A+B all at once to toggle field-centric.
    private boolean botCentric = true;

    // Drive stick direction: -1 = inverted (current), 1 = original direction.
    static final double STICK_SIGN = -1;

    // X/Y/A/B chord handling. Each press is held for CHORD_WINDOW_MS before its action fires, so
    // pressing all four together never triggers the individual actions.
    static final int FACE_X = 0, FACE_Y = 1, FACE_A = 2, FACE_B = 3;
    static final long CHORD_WINDOW_MS = 80;
    private final long[] facePending = {-1, -1, -1, -1};
    private boolean chordLatched = false;

    static final long TELEMETRY_INTERVAL_MS = 200;
    private long nextTelemetryMs = 0;
    private ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0, maxLoopMs = 0;
    private int loopCount = 0;
    private long hideTelemetryUntil = 0;
    private String lastAction = "none";
    private double lastActionAt = 0;
    private int aimAttempts = 0, aimSuccesses = 0, shotCount = 0;
    private boolean lastAimSuccess = false;
    private double lastShotDist = 0, lastShotRpm = 0;
    private int pipeline=1;

    private TelemetryCsv csv;

    // Log clearing: 0 = normal, 1 = wait for X+Y+A+B, 2 = wait for release,
    // 3 = wait for Y, 4 = cleared, wait for release
    private int clearStage = 0;

    private void mark(String action) {
        if (csv != null) csv.event(action);
        lastAction = action;
        lastActionAt = getRuntime();
    }

    public Limelight lime;
    public Path parkingPath() {
        Pose currentPose = follower.pose();
        Pose targetPose = new Pose(45.15, 85.64, Math.toRadians(90));

        return Paths.line(currentPose, targetPose)
                .linear(currentPose.heading(), Math.toRadians(90), 0.8);
    }

    // =====================================================================
    // MAIN
    // =====================================================================
    @Override
    public void runOpMode()  {
        abort = false;
        abortRequested = false;

        DcMotor FrontLeft = hardwareMap.get(DcMotor.class, "LUmotor");
        DcMotor FrontRight = hardwareMap.get(DcMotor.class, "RUmotor");
        DcMotor BackLeft = hardwareMap.get(DcMotor.class, "LBmotor");
        DcMotor BackRight = hardwareMap.get(DcMotor.class, "RBmotor");
        DcMotorEx Shoot = DualShooter.create(hardwareMap);   // outtake + outtake2
        DcMotor Intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor Gate = hardwareMap.get(DcMotor.class, "transfer");
        Servo depollinator= hardwareMap.get(Servo.class, "depop");
        Servo depollinator2 = hardwareMap.get(Servo.class, "depop2");
        VoltageSensor ControlHub_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        //1 is red_close, 2 is blue_close, 3 is red_far 4 is blue_far
        BLUE = startBlue();   // keep in sync with the starting pipeline on every run
        telemetry.addData("BLUE",BLUE);
        lime = new Limelight( hardwareMap, 0) ;
        lime.setAlliance(BLUE ? 1 : 2);
        DcMotorEx intakeEx = (DcMotorEx) Intake;

        List<DcMotor> allMotors = Arrays.asList(
                FrontLeft, FrontRight, BackLeft, BackRight
        );
        setupDriveMotors(allMotors);

        ftc_fns.set_motor_orientations_PIDF_and_zero_power_behavior(
                FrontLeft, FrontRight, BackLeft, BackRight,
                Shoot, Intake, Gate
        );

        setupTelemetryAndHubs();

        double curr_vol = ControlHub_VoltageSensor.getVoltage();
        double power_adj = ftc_fns.adjust_power(curr_vol, telemetry);

        initFollower();
        waitForStart();
        csv = new TelemetryCsv(this, "tele_base", follower, lime);
        csv.start();

        // Unjam, home against the hard stop (zero), then go up to open and back down to closed.
        homeGate(Gate, Intake, Shoot, depollinator, depollinator2);

        // Whatever way the robot is facing right now becomes field-forward. Captured once, never reset.
        follower.update();
        fieldForwardOffset = follower.pose().heading();
        mark("field-forward locked to start heading");

        Thread watchdog = startWatchdog();

        loopTimer.reset();
        while (opModeIsActive()) {

            if (abortRequested) {
                abortSoftReset(FrontLeft, FrontRight, BackLeft, BackRight, Shoot, Intake, Gate, depollinator,depollinator2);
                continue;
            }

            // ---- Logitech button: lock all controls until the log clear sequence is done ----
            if (gamepad1.guideWasPressed() && clearStage == 0) {
                startClearMode(Shoot, Intake, Gate);
            }
            if (clearStage != 0) {
                runClearMode(Intake, Gate);
                continue;
            }

            // ---- X+Y+A+B chord: toggle robot-centric / field-centric and do nothing else ----
            long faceNow = System.currentTimeMillis();
            if (gamepad1.xWasPressed()) facePending[FACE_X] = faceNow;
            if (gamepad1.yWasPressed()) facePending[FACE_Y] = faceNow;
            if (gamepad1.aWasPressed()) facePending[FACE_A] = faceNow;
            if (gamepad1.bWasPressed()) facePending[FACE_B] = faceNow;
            boolean allFaceDown = gamepad1.x && gamepad1.y && gamepad1.a && gamepad1.b;
            boolean anyFaceDown = gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b;
            if (allFaceDown && !chordLatched) {
                chordLatched = true;
                Arrays.fill(facePending, -1);
                botCentric = !botCentric;
                if (!botCentric) {
                    // Whichever way the robot faces now becomes field-forward
                    fieldForwardOffset = follower.pose().heading();
                    reversedField = false;
                }
                mark("drive mode: " + (botCentric ? "ROBOT-centric" : "FIELD-centric"));
            }
            if (!anyFaceDown) chordLatched = false;

            if (faceReady(FACE_B, faceNow)) cyclePipeline();

            // Left stick button: toggle reversed field-centric
            if (gamepad1.leftStickButtonWasPressed()) {
                reversedField = !reversedField;
                mark("field-centric " + (reversedField ? "REVERSED" : "normal"));
            }

            updateLoopTiming();

            long nowMs = System.currentTimeMillis();
            if (nowMs >= hideTelemetryUntil && nowMs >= nextTelemetryMs) {
                nextTelemetryMs = nowMs + TELEMETRY_INTERVAL_MS;

                telemetrySystem(ControlHub_VoltageSensor, curr_vol, power_adj);
                telemetryEvents();
                telemetryFlags(nowMs);
                telemetryDrive(FrontLeft, FrontRight, BackLeft, BackRight);
                telemetryShooter(Shoot);
                telemetryIntake(Intake, intakeEx);
                telemetryGate(Gate);
                telemetryDepollinator(depollinator);
                telemetryLimelight();
                telemetryButtons();
                csv.state = "shooterOn=" + shoot_toggle + " gateOpen=" + gateToggleOpen
                        + " aim=" + aimSuccesses + "/" + aimAttempts + " shots=" + shotCount
                        + " shotDist=" + lastShotDist + " shotRpm=" + lastShotRpm
                        + " botCentric=" + botCentric + " hold=" + holding + " blue=" + BLUE;
                telemetry.update();
            }

            follower.update();

            if (faceReady(FACE_Y, faceNow)) {
                if(depol){retractDepollinator(depollinator,depollinator2);depol=false;}else{pulseDepollinator(depollinator,depollinator2);depol=true;}
            };


            if (gamepad1.bWasPressed()) {
                positionHold = !positionHold;
                mark("position hold " + (positionHold ? "ON" : "OFF"));
            }
            if (!automatedDrive) driveOrHold();

            // Heading re-zero disabled: field-forward is locked to the start heading and never reset.
            // if (gamepad1.dpad_left) rezeroHeading();

            spitout_trigger = gamepad1.left_trigger;
            shoot_trigger = gamepad1.right_trigger;
            updateGateToggle(Gate, Intake);
            updateIntake(Intake, power_adj);
            enforceGate(Gate);
            updateRecoveryBoost(Shoot);

            if (gamepad1.leftBumperWasPressed()) toggleShooter(Shoot);
            if(gamepad1.dpadRightWasPressed()) {
                releaseHold();
                spit_shooter(Shoot);
                stickIdleTimer.reset();
            }
            if (faceReady(FACE_X, faceNow)) {
                releaseHold();
                follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
                follower.update();
                homeGate(Gate, Intake, Shoot, depollinator, depollinator2);
                stickIdleTimer.reset();
            }

            if (gamepad1.dpadDownWasPressed()) {
                adjustShooterRpm(-50, "dpad-down");
            } else if (gamepad1.dpadUpWasPressed()) {
                adjustShooterRpm(50, "dpad-up");
            }

            if (faceReady(FACE_A, faceNow) && manualZeroState == 0) {
                releaseHold();   // otherwise the hold would undo the auto-aim turn
                autoShoot(Intake, Gate, FrontLeft, FrontRight, BackLeft, BackRight, Shoot, power_adj);
                stickIdleTimer.reset();   // let the aim turn settle, then hold the NEW heading
            }
            // D-pad left: shoot while moving, independently of the original A-button auto-shot.
            if (gamepad1.dpadLeftWasPressed() && manualZeroState == 0) {
                movingAutoShoot(Intake, Gate, Shoot);
            }
            //if (gamepad1.dpadRightWasPressed()) startParkPath();

            //if (automatedDrive && (gamepad1.backWasPressed() || !follower.isBusy())) stopParkPath();
        }

        watchdog.interrupt();
        csv.close();
    }

    // =====================================================================
    // INIT
    // =====================================================================
    private void setupDriveMotors(List<DcMotor> allMotors) {
        allMotors.forEach(motor -> {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        });
    }

    private void setupTelemetryAndHubs() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    private void initFollower() {
        follower = Constants.create(hardwareMap);
        follower.setPose(
                startPose == null ? p.of(120.5, 131.685, Math.toRadians(0)) : startPose);
        follower.update();
    }

    /** Unjams, homes the gate on its hard stop, then drives it open and closed. */
    private void homeGate(DcMotor Gate, DcMotor Intake, DcMotorEx Shoot,
                          Servo depollinator, Servo depollinator2) {
        depollinator.setPosition(0.1);
        depollinator2.setPosition(0.1);
        depol = false;
        gateHold = false;
        shoot_toggle = false;   // zeroing stops the flywheel

        // Reverse flywheel, reverse intake, push into the hard stop, zero
        ftc_fns.zero_gate(Gate, Intake, Shoot);
        gate_zeroed = true;

        openGate(Gate, Intake);
        waitForGate(Gate);
        closeGate(Gate);
        waitForGate(Gate);

        gateToggleOpen = false;
        mark("gate homed: unjam -> hard stop -> open -> closed");
    }

    /** Open the gate and remember its target so it can be held there. */
    private void openGate(DcMotor Gate, DcMotor Intake) {
        ftc_fns.lift_gate(false, Gate, Intake);
        captureGateTarget(Gate);
    }

    /** Close the gate and remember its target so it can be held there. */
    private void closeGate(DcMotor Gate) {
        ftc_fns.close_gate(Gate);
        captureGateTarget(Gate);
    }

    private void captureGateTarget(DcMotor Gate) {
        gateHoldTarget = Gate.getTargetPosition();
        gateHold = true;
    }

    /** Called every loop: keeps the gate driving to its commanded position at full hold power. */
    private void enforceGate(DcMotor Gate) {
        if (!gateHold || manualZeroState != 0) return;
        if (Gate.getTargetPosition() != gateHoldTarget) Gate.setTargetPosition(gateHoldTarget);
        if (Gate.getMode() != DcMotor.RunMode.RUN_TO_POSITION) Gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (Math.abs(Gate.getPower() - GATE_HOLD_POWER) > 0.001) Gate.setPower(GATE_HOLD_POWER);
    }

    /** Waits for a RUN_TO_POSITION gate move to finish (or time out). */
    private void waitForGate(DcMotor Gate) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && Gate.isBusy() && t.milliseconds() < GATE_MOVE_TIMEOUT_MS) {
            // wait for RUN_TO_POSITION to finish
        }
    }

    /** Own thread so Start+Back still works while the main loop is blocked inside auto_aim() etc. */
    private Thread startWatchdog() {
        Thread watchdog = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !isStopRequested()) {
                if (gamepad1.start && gamepad1.back) {
                    abort = true;
                    abortRequested = true;
                }
                try { Thread.sleep(20); } catch (InterruptedException e) { return; }
            }
        });
        watchdog.start();
        return watchdog;
    }

    // =====================================================================
    // ABORT / PIPELINE / TIMING
    // =====================================================================
    private void abortSoftReset(DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight,
                                DcMotorEx Shoot, DcMotor Intake, DcMotor Gate, Servo depollinator, Servo depollinator2) {
        FrontLeft.setPower(0); FrontRight.setPower(0);
        BackLeft.setPower(0);  BackRight.setPower(0);
        Shoot.setPower(0);
        Intake.setPower(0);
        follower.manual();
        automatedDrive = false;
        holding = false;
        stickIdleTimer.reset();
        manualZeroState = 0;
        clearStage = 0;
        gateTriggerPrev = false;
        gateToggleOpen = false;
        shoot_toggle = false;
        depollinator.setPosition(0.1);
        depollinator2.setPosition(0.1);
        depol = false;
        closeGate(Gate);
        abort = false;
        abortRequested = false;
        mark("ABORT: soft reset");
    }

    // =====================================================================
    // LOG CLEAR (Logitech button, then X+Y+A+B together, then Y)
    // =====================================================================
    private void startClearMode(DcMotorEx Shoot, DcMotor Intake, DcMotor Gate) {
        clearStage = 1;
        releaseHold();
        Shoot.setVelocity(0);
        Shoot.setPower(0);
        Intake.setPower(0);
        shoot_toggle = false;
        boostCount = 0;
        boostArmed = false;
        gateToggleOpen = false;
        closeGate(Gate);
        mark("controls LOCKED for log clear");
    }

    /** Runs instead of the normal controls while locked. */
    private void runClearMode(DcMotor Intake, DcMotor Gate) {
        // Read every press so nothing is left waiting to fire after unlocking
        boolean yPressed = gamepad1.yWasPressed();
        gamepad1.xWasPressed(); gamepad1.aWasPressed(); gamepad1.bWasPressed();
        gamepad1.leftBumperWasPressed(); gamepad1.leftStickButtonWasPressed();
        gamepad1.dpadUpWasPressed(); gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed(); gamepad1.dpadRightWasPressed();
        gamepad1.backWasPressed(); gamepad1.guideWasPressed();

        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
        Intake.setPower(0);
        enforceGate(Gate);

        boolean allDown = gamepad1.x && gamepad1.y && gamepad1.a && gamepad1.b;
        boolean anyDown = gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b;

        if (clearStage == 1 && allDown) {
            clearStage = 2;
        } else if (clearStage == 2 && !anyDown) {
            clearStage = 3;
        } else if (clearStage == 3 && yPressed && !gamepad1.x && !gamepad1.a && !gamepad1.b) {
            mark(csv.clear() ? "log CLEARED" : "log clear FAILED");
            clearStage = 4;
        } else if (clearStage == 4 && !anyDown) {
            clearStage = 0;
            Arrays.fill(facePending, -1);
            chordLatched = false;
            gateTriggerPrev = gamepad1.right_trigger > TRIGGER_DEADBAND;
            intakeHeldPrev = false;
            stickIdleTimer.reset();
            nextTelemetryMs = System.currentTimeMillis() + 1500;   // leave the result on screen
        }

        String message = clearStage == 1 ? "Press X+Y+A+B together"
                : clearStage == 2 ? "Release all buttons"
                : clearStage == 3 ? "Press Y to erase the log"
                : lastAction;
        telemetry.addData("CONTROLS LOCKED", message);
        telemetry.addLine("Start+Back cancels");
        telemetry.update();
    }

    private void cyclePipeline() {
        BLUE=!BLUE;
        lime.setAlliance(BLUE?1:2);
        mark("B alliance: " + (BLUE ? "blue" : "red"));
    }

    private void updateLoopTiming() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if (loopCount++ > 5) maxLoopMs = Math.max(maxLoopMs, loopMs);
    }

    // =====================================================================
    // DRIVE
    // =====================================================================
    /** True once the face-button press has waited out the chord window (and no chord is active). */
    private boolean faceReady(int i, long now) {
        if (facePending[i] < 0) return false;
        if (chordLatched) { facePending[i] = -1; return false; }
        if (now - facePending[i] >= CHORD_WINDOW_MS) { facePending[i] = -1; return true; }
        return false;
    }

    /** Heading fed to the drive math. Robot-centric = 0 (no rotation of the stick inputs). */
    private double driveHeading() {
        if (botCentric) return 0;
        // Heading relative to field-forward.
        // Optional 180 degree flip if reversedField is toggled on.
        return follower.pose().heading() - fieldForwardOffset + (reversedField ? Math.PI : 0);
    }

    private void driveManual() {
        DrivePowers powers = ManualDrive.fieldCentric(
                STICK_SIGN * gamepad1.left_stick_y,
                STICK_SIGN * gamepad1.left_stick_x,
                STICK_SIGN * gamepad1.right_stick_x,
                driveHeading()
        );
        follower.manual(powers);
        follower.update();
    }

    /** Sticks moved: normal driving. Sticks released: save the pose once and hold it. */
    private void driveOrHold() {
        boolean sticksActive = Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND
                || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
        if (sticksActive || !positionHold) {
            stickIdleTimer.reset();
            holding = false;
            driveManual();
        } else if (!holding) {
            if (stickIdleTimer.milliseconds() < HOLD_SETTLE_MS) {
                driveManual();
            } else {
                follower.hold(follower.pose());   // follower.update() in the main loop does the correcting
                holding = true;
            }
        }
    }

    /** Stop holding before anything that blocks the loop or drives the motors directly. */
    private void releaseHold() {
        stickIdleTimer.reset();
        if (!holding) return;
        holding = false;
        follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
        follower.update();
    }

    private void startParkPath() {
        holding = false;
        follower.follow(parkingPath());
        automatedDrive = true;
        mark("dpad-right park path started");
    }

    private void stopParkPath() {
        follower.manual();
        automatedDrive = false;
        mark("park path ended / cancelled");
    }

    // =====================================================================
    // DEPOLLINATOR
    // =====================================================================
    private void pulseDepollinator(Servo depollinator,Servo depollinator2) {
        depollinator.setPosition(0.5);
        depollinator2.setPosition(0.5);
        mark("Y depollinator pulse");
    }

    private void retractDepollinator(Servo depollinator,Servo depollinator2) {
        depollinator.setPosition(0.1);depollinator2.setPosition(0.1);
    }

    /** Right trigger: gate TOGGLE (press once = open, press again = close). Called every loop. */
    private void updateGateToggle(DcMotor Gate, DcMotor Intake) {
        boolean gateTriggerHeld = shoot_trigger > TRIGGER_DEADBAND;
        if (gateTriggerHeld && !gateTriggerPrev && manualZeroState == 0) {
            gateToggleOpen = !gateToggleOpen;
            if (gateToggleOpen) {
                openGate(Gate, Intake);
                mark("R-trigger gate OPEN");
            } else {
                closeGate(Gate);
                mark("R-trigger gate CLOSED");
            }
        }
        gateTriggerPrev = gateTriggerHeld;
    }

    /**
     * RB held: pickup power when gate is closed, feed power when gate is open (to shoot).
     * Left trigger (spit-out) overrides RB. Called every loop.
     */
    private void updateIntake(DcMotor Intake, double power_adj) {
        boolean intakeHeld = gamepad1.right_bumper && manualZeroState == 0;
        double desired;
        if (spitout_trigger > TRIGGER_DEADBAND) {
            desired = -spitout_trigger;
        } else if (intakeHeld) {
            desired = (gateToggleOpen
                    ? ftc_fns.shoot_trigger_intake_pwr
                    : ftc_fns.ball_pickup_intake_pwr) * power_adj;
        } else {
            desired = INTAKE_IDLE_POWER;
        }
        if (Math.abs(Intake.getPower() - desired) > 0.001) {
            Intake.setPower(desired);
        }
        if (intakeHeld && !intakeHeldPrev) mark("RB intake HOLD");
        if (!intakeHeld && intakeHeldPrev) mark("RB intake released");
        intakeHeldPrev = intakeHeld;
    }

    /**
     * While feeding, every time a ball drops the flywheel speed, raise the target rpm one more step.
     * Steps stack (+4%, +8%, +12%, ...) and reset when the gate closes.
     */
    private void updateRecoveryBoost(DcMotorEx Shoot) {
        double baseRpm = ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE;
        if (shoot_toggle && gateToggleOpen) {
            stackBoost(Shoot, baseRpm);
        } else if (boostCount > 0 || boostArmed) {
            if (shoot_toggle && boostCount > 0) {
                ftc_fns.set_shooter_speed(baseRpm, false, Shoot, telemetry, gamepad1);
            }
            boostCount = 0;
            boostArmed = false;
        }
    }

    /** One step of the stacking boost logic. Call every loop while balls are being fed. */
    private void stackBoost(DcMotorEx Shoot, double baseRpm) {
        double curRpm = baseRpm * (1 + (RECOVERY_BOOST - 1) * boostCount);
        double curTps = ftc_fns.convert_rpm_to_tps(curRpm);
        double vel = Shoot.getVelocity();
        if (boostArmed) {
            if (vel < DIP_FRACTION * curTps && boostCount < MAX_BOOST_STEPS) {
                boostCount++;
                ftc_fns.set_shooter_speed(baseRpm * (1 + (RECOVERY_BOOST - 1) * boostCount),
                        false, Shoot, telemetry, gamepad1);
                boostArmed = false;
            }
        } else if (vel >= RECOVER_FRACTION * curTps) {
            boostArmed = true;   // only start watching for a dip once the flywheel is up to speed
        }
    }

    /** Brief reverse of flywheel and intake right before shooting. */
    private void reversePulse(DcMotorEx Shoot, DcMotor Intake) {
        // Let a spinning flywheel coast down first so it isn't slammed into reverse
        Shoot.setVelocity(0);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !abortRequested && Math.abs(Shoot.getVelocity()) > 100
                && t.milliseconds() < REVERSE_SETTLE_MS) {
            // wait
        }
        Shoot.setPower(0);
        Shoot.setDirection(DcMotorSimple.Direction.REVERSE);
        Shoot.setPower(REVERSE_SHOOT_POWER);
        Intake.setPower(-REVERSE_INTAKE_POWER);
        t.reset();
        while (opModeIsActive() && !abortRequested && t.milliseconds() < REVERSE_MS) {
            // wait
        }
        Shoot.setPower(0);
        Shoot.setVelocity(0);
        Shoot.setDirection(DcMotorSimple.Direction.FORWARD);
        Intake.setPower(0);
    }

    /** Open the gate once and run the intake for AUTO_FEED_MS so every ball gets fed, with stacking boost. */
    private void feedAllBalls(double baseRpm, DcMotorEx Shoot, DcMotor Intake, DcMotor Gate, double power_adj) {
        boostCount = 0;
        boostArmed = false;

        openGate(Gate, Intake);
        waitForGate(Gate);

        double feedPower = 1.0; // maximum intake power while auto-feeding
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !abortRequested && t.milliseconds() < AUTO_FEED_MS) {
            Intake.setPower(feedPower);
            enforceGate(Gate);
            stackBoost(Shoot, baseRpm);
        }

        Intake.setPower(0);
        boostCount = 0;
        boostArmed = false;
        closeGate(Gate);
        waitForGate(Gate);
    }

    // =====================================================================
    // SHOOTER
    // =====================================================================
    /** Left bumper: spin shooter up / down. */
    private void toggleShooter(DcMotorEx Shoot) {
        shoot_toggle = ! shoot_toggle;
        if (Shoot.getVelocity() > ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE * 0.8)
        ) {
            ftc_fns.set_shooter_speed(
                    0, false, Shoot, telemetry, gamepad1);
            shoot_toggle = false;
        }
        if (shoot_toggle) {
            ftc_fns.set_shooter_speed(
                    ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE, true, Shoot, telemetry, gamepad1);
        } else {
            ftc_fns.set_shooter_speed(
                    0, false, Shoot, telemetry, gamepad1);
        }
        mark("LB shooter " + (shoot_toggle ? "ON" : "OFF"));
    }
    public void spit_shooter(DcMotorEx Shoot){
        telemetry.addData("spitting"," ");
        telemetry.update();
        Shoot.setDirection(DcMotorSimple.Direction.REVERSE);
        Shoot.setPower(0);
        sleep(100);
        Shoot.setPower(0.8);
        sleep(2000);
        Shoot.setPower(0);
        Shoot.setVelocity(0);
        Shoot.setDirection(DcMotorSimple.Direction.FORWARD);
    }
    /** D-pad up / down: base shooter rpm +/- 50. */
    private void adjustShooterRpm(int delta, String button) {
        ftc_fns.near_shot_shooter_rpm += delta;   // LB pre-spin speed
        ftc_fns.shot_rpm_trim += delta;           // auto-shot table offset
        mark(button + " rpm " + String.format("%+d", delta));
    }

    // =====================================================================
    // AUTO AIM + SHOOT
    // =====================================================================
    private void autoShoot(DcMotor Intake, DcMotor Gate, DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight, DcMotorEx Shoot, double power_adj) {
        Intake.setPower(0);
        int near_shot = 1;

        telemetry.addData("Near Shot 1:", near_shot);

        // Make sure the gate starts closed; the toggle state follows the gate.
        if (Gate.getCurrentPosition() > (ftc_fns.gate_closed_position + ftc_fns.gate_up_position) / 2 || gateToggleOpen) {
            closeGate(Gate);
        }
        gateToggleOpen = false;

        aimAttempts++;
        ftc_2025_functions.AimResultPair result_pair = ftc_fns.auto_aim(
                BLUE, true, FrontLeft, FrontRight, BackLeft, BackRight,
                lime, telemetry, gamepad1);
        boolean aimed = result_pair.isSuccess();
        lastAimSuccess = aimed;

        telemetry.addData("auto aim status: ", lastAimSuccess);
        telemetry.update();

        if (abortRequested) {
            mark("A shot cancelled by abort");
        } else if (aimed) {
            aimSuccesses++;
            double dist = ftc_fns.get_dist_safe(lime, true);
            telemetry.addData("Near shot aim succeeded - distance", dist);
            double shotRpm = Math.max(0, ftc_fns.rpm_for_distance(dist) - 50.0); // table result minus 50 RPM
            lastShotDist = dist;
            lastShotRpm = shotRpm;
            // reversePulse(Shoot, Intake);   // brief reverse right before shooting
            ftc_fns.set_shooter_speed(
                    shotRpm,
                    true, Shoot, telemetry, gamepad1);
            if (CUSTOM_AUTO_FEED) {
                feedAllBalls(shotRpm, Shoot, Intake, Gate, power_adj);
            } else {
                // make_near_shot opens the gate, shoots, then closes it again
                ftc_fns.make_near_shot(power_adj, true, true, Intake, Gate);
            }
            captureGateTarget(Gate);
            gateToggleOpen = false;
            shotCount++;
            mark(String.format("A auto-shot @ %.2f m, %.0f rpm", dist, shotRpm));
            // End the auto-shot with a zero velocity target; do not re-power the flywheel.
            Shoot.setVelocity(0);
            shoot_toggle = false;
            boostCount = 0;
            boostArmed = false;
        } else {
            mark("A aim FAILED");
            hideTelemetryUntil = System.currentTimeMillis() + 5000;
        }
    }

    // D-pad left: independent shoot-while-moving mode. A-button autoShoot() is unchanged.
    // Match ftc_2025_functions.auto_aim(skip_y=true): target X = 0, tolerance = 3.5 degrees.
    private static final double MOVING_AIM_TARGET_X = 0.0;
    private static final double MOVING_AIM_TOLERANCE_DEG = 3.5;
    private static final double MOVING_MIN_VALID_DISTANCE = 0.5; // same validity threshold as get_dist_safe()
    private static final long MOVING_RPM_UPDATE_MS = 200;
    private static final double MOVING_RPM_CHANGE_THRESHOLD = 15.0;
    private static final long MOVING_FEED_TIMEOUT_MS = AUTO_FEED_MS + 6000;

    // Heading controller for moving aim (tune on the robot)
    private static final double AIM_KP = 1.2;            // turn power per radian of error
    private static final double AIM_KD = 0.08;           // damping
    private static final double AIM_KFF = 0.25;          // turns ahead while strafing
    private static final double AIM_KS = 0.07;           // overcomes friction
    private static final double AIM_MAX_TURN = 0.6;
    private static final double AIM_DEADBAND_DEG = 1.0;
    private static final double CAMERA_LATENCY_S = 0.05;
    private static final double MAX_PREDICT_FEED_MS = 2000; // longest it will feed without seeing the tag
    private static final double INCHES_PER_METER = 39.37;

    // Remembered hive position on the field. Kept between D-pad left presses.
    private double goalX = Double.NaN, goalY = Double.NaN;
    private boolean goalIsBlue;
    private double prevX, prevY, prevHeading, velX, velY, omega;
    private long prevNanos = 0;
    private final ElapsedTime sinceVision = new ElapsedTime();

    private enum MovingShotStage {
        AIM, REVERSE_SETTLE, REVERSE, SPIN_UP, OPEN_GATE, FEED, CLOSE_GATE
    }

    private static double wrapAngle(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private void startMovingAim() {
        if (goalIsBlue != BLUE) goalX = goalY = Double.NaN;  // alliance changed
        goalIsBlue = BLUE;
        velX = velY = omega = 0;
        prevNanos = 0;
    }

    /** Drives and aims. Returns heading error in degrees, or NaN if the hive has never been seen. */
    private double driveWhileMovingAim(double referenceHeading, double tx, double visionDist) {
        Pose pose = follower.pose();
        long now = System.nanoTime();
        if (prevNanos != 0) {
            double dt = Math.max((now - prevNanos) / 1e9, 0.001);
            velX += 0.3 * ((pose.x() - prevX) / dt - velX);
            velY += 0.3 * ((pose.y() - prevY) / dt - velY);
            omega += 0.3 * (wrapAngle(pose.heading() - prevHeading) / dt - omega);
        }
        prevNanos = now;
        prevX = pose.x();
        prevY = pose.y();
        prevHeading = pose.heading();

        // Tag visible: correct the remembered hive position
        if (Double.isFinite(tx) && Double.isFinite(visionDist) && visionDist >= MOVING_MIN_VALID_DISTANCE) {
            double bearing = pose.heading() - omega * CAMERA_LATENCY_S
                    - Math.toRadians(tx - MOVING_AIM_TARGET_X);
            double seenX = pose.x() + visionDist * INCHES_PER_METER * Math.cos(bearing);
            double seenY = pose.y() + visionDist * INCHES_PER_METER * Math.sin(bearing);
            if (Double.isNaN(goalX)) {
                goalX = seenX;
                goalY = seenY;
            } else {
                // Correct faster after a long gap, since odometry may have drifted
                double blend = sinceVision.milliseconds() > 500 ? 0.5 : 0.15;
                goalX += blend * (seenX - goalX);
                goalY += blend * (seenY - goalY);
            }
            sinceVision.reset();
        }

        // Tag visible or not: aim from the current odometry position
        double turn = 0;
        double errorDeg = Double.NaN;
        if (!Double.isNaN(goalX)) {
            double rx = goalX - pose.x();
            double ry = goalY - pose.y();
            double error = wrapAngle(Math.atan2(ry, rx) - pose.heading());
            double bearingRate = (ry * velX - rx * velY) / Math.max(rx * rx + ry * ry, 1.0);
            errorDeg = Math.toDegrees(error);

            turn = AIM_KP * error + AIM_KFF * bearingRate + AIM_KD * (bearingRate - omega);
            if (Math.abs(errorDeg) > AIM_DEADBAND_DEG) turn += Math.copySign(AIM_KS, error);
            turn = Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
        }

        // Leave motor power for turning, even at full stick
        double driveScale = 1.0 - Math.abs(turn);
        follower.manual(ManualDrive.fieldCentric(
                STICK_SIGN * gamepad1.left_stick_y * driveScale,
                STICK_SIGN * gamepad1.left_stick_x * driveScale,
                turn,
                pose.heading() - referenceHeading));
        follower.update();
        return errorDeg;
    }

    /** Non-blocking shot stages inside a dedicated driving loop, so even gate moves and
     *  flywheel spin-up never interrupt translation or continuous steering. */
    private void movingAutoShoot(DcMotor Intake, DcMotor Gate, DcMotorEx Shoot) {
        follower.update();
        final double referenceHeading = follower.pose().heading();
        releaseHold();
        holding = false;
        Intake.setPower(0);
        if (Gate.getCurrentPosition() > (ftc_fns.gate_closed_position + ftc_fns.gate_up_position) / 2 || gateToggleOpen) {
            closeGate(Gate);
        }
        gateToggleOpen = false;
        shoot_toggle = false;
        boostCount = 0;
        boostArmed = false;
        aimAttempts++;
        lastAimSuccess = false;
        mark("Dpad-left moving auto-shot started");

        MovingShotStage stage = MovingShotStage.AIM;
        ElapsedTime stageTimer = new ElapsedTime();
        ElapsedTime loopClock = new ElapsedTime();
        double lastLoop = loopClock.milliseconds();
        double fedMs = 0;
        double baseRpm = 0;
        boolean feedingLastLoop = false;
        long nextRpmUpdate = 0;
        long nextMovingTelemetry = 0;
        double firstSpinCommandMs = -1;
        boolean completed = false;
        boolean cancelled = false;
        String finishReason = "stopped";

        startMovingAim();

        try {
            while (opModeIsActive() && !isStopRequested() && !abortRequested) {
                // D-pad left again (or Back, like normal autoaim) cancels this mode.
                if (gamepad1.dpadLeftWasPressed() || gamepad1.backWasPressed()) {
                    cancelled = true;
                    finishReason = "cancelled";
                    break;
                }

                follower.update();
                // Use the exact same aim-reading source as ftc_fns.get_lime_reading(),
                // not the separate getxFromTag() telemetry accessor.
                double[] aimReading = lime.getAimReading();
                boolean targetVisible = aimReading != null && aimReading.length >= 1
                        && Double.isFinite(aimReading[0]);
                double errorDeg = driveWhileMovingAim(referenceHeading,
                        targetVisible ? aimReading[0] : Double.NaN,
                        targetVisible ? lime.getDistance() : Double.NaN);
                // From here on, bearing and distance come from the remembered hive position.
                boolean known = Double.isFinite(errorDeg);
                double tx = -errorDeg;
                double dist = known ? Math.hypot(goalX - follower.pose().x(),
                        goalY - follower.pose().y()) / INCHES_PER_METER : Double.NaN;
                boolean distanceValid = known && dist >= MOVING_MIN_VALID_DISTANCE;
                boolean aligned = known && sinceVision.milliseconds() < MAX_PREDICT_FEED_MS
                        && Math.abs(errorDeg) <= MOVING_AIM_TOLERANCE_DEG;
                enforceGate(Gate);

                double loopNow = loopClock.milliseconds();
                double deltaMs = loopNow - lastLoop;
                lastLoop = loopNow;
                long now = System.currentTimeMillis();
                // Count time only when the previous loop actually commanded the intake to feed.
                if (stage == MovingShotStage.FEED && feedingLastLoop) fedMs += deltaMs;

                // Recalculate distance-based RPM as the robot translates, using the original
                // RPM table and -50 RPM adjustment. Avoid calling the blocking auto_aim helper.
                if ((stage == MovingShotStage.SPIN_UP || stage == MovingShotStage.OPEN_GATE
                        || stage == MovingShotStage.FEED) && distanceValid && now >= nextRpmUpdate) {
                    nextRpmUpdate = now + MOVING_RPM_UPDATE_MS;
                    double nextRpm = Math.max(0, ftc_fns.rpm_for_distance(dist) - 50.0);
                    if (baseRpm == 0 || Math.abs(nextRpm - baseRpm) >= MOVING_RPM_CHANGE_THRESHOLD) {
                        if (Double.isFinite(nextRpm) && nextRpm > 0) {
                            baseRpm = nextRpm;
                            if (firstSpinCommandMs < 0) firstSpinCommandMs = loopNow;
                            lastShotDist = dist;
                            lastShotRpm = baseRpm;
                            ftc_fns.set_shooter_speed(baseRpm * (1 + (RECOVERY_BOOST - 1) * boostCount),
                                    false, Shoot, telemetry, gamepad1);
                            // A changed distance/RPM command is not itself a ball-induced speed dip.
                            boostArmed = false;
                        }
                    }
                }

                switch (stage) {
                    case AIM:
                        if (aligned && distanceValid) {
                            lastAimSuccess = true;
                            aimSuccesses++;
                            Shoot.setVelocity(0);
                            stage = MovingShotStage.REVERSE_SETTLE;
                            stageTimer.reset();
                        } else if (stageTimer.milliseconds() >= ftc_fns.max_aim_ms) {
                            finishReason = "aim timeout";
                            cancelled = true;
                        }
                        break;
                    case REVERSE_SETTLE:
                        if (Math.abs(Shoot.getVelocity()) <= 100 || stageTimer.milliseconds() >= REVERSE_SETTLE_MS) {
                            Shoot.setPower(0);
                            Shoot.setDirection(DcMotorSimple.Direction.REVERSE);
                            Shoot.setPower(REVERSE_SHOOT_POWER);
                            Intake.setPower(-REVERSE_INTAKE_POWER);
                            stage = MovingShotStage.REVERSE;
                            stageTimer.reset();
                        }
                        break;
                    case REVERSE:
                        if (stageTimer.milliseconds() >= REVERSE_MS) {
                            Shoot.setPower(0);
                            Shoot.setVelocity(0);
                            Shoot.setDirection(DcMotorSimple.Direction.FORWARD);
                            Intake.setPower(0);
                            stage = MovingShotStage.SPIN_UP;
                            stageTimer.reset();
                        }
                        break;
                    case SPIN_UP:
                        // Same RPM tolerance and wait limit as set_shooter_speed(..., true),
                        // except we still drive and require a valid, aligned target before feeding.
                        double targetTps = ftc_fns.convert_rpm_to_tps(baseRpm);
                        boolean atSpeed = targetTps > 0 && Math.abs(Shoot.getVelocity() / targetTps - 1)
                                <= ftc_fns.shooter_rpm_tolerance;
                        boolean spinWaitExpired = firstSpinCommandMs >= 0
                                && loopNow - firstSpinCommandMs >= ftc_fns.shooter_wait_timeout_ms;
                        if (aligned && distanceValid && baseRpm > 0 && (atSpeed || spinWaitExpired)) {
                            openGate(Gate, Intake);
                            stage = MovingShotStage.OPEN_GATE;
                            stageTimer.reset();
                        } else if (stageTimer.milliseconds() >= ftc_fns.max_aim_ms + ftc_fns.shooter_wait_timeout_ms) {
                            finishReason = "spin-up or aim timeout";
                            cancelled = true;
                        }
                        break;
                    case OPEN_GATE:
                        if (!Gate.isBusy() || stageTimer.milliseconds() >= GATE_MOVE_TIMEOUT_MS) {
                            boostCount = 0;
                            boostArmed = false;
                            fedMs = 0;
                            feedingLastLoop = false;
                            stage = MovingShotStage.FEED;
                            stageTimer.reset();
                        }
                        break;
                    case FEED:
                        if (fedMs >= AUTO_FEED_MS || stageTimer.milliseconds() >= MOVING_FEED_TIMEOUT_MS) {
                            Intake.setPower(0);
                            feedingLastLoop = false;
                            boostCount = 0;
                            boostArmed = false;
                            closeGate(Gate);
                            stage = MovingShotStage.CLOSE_GATE;
                            stageTimer.reset();
                        } else {
                            // Keep correcting the aim while translating. Pause feeding when the
                            // robot is off target or the tag has been gone too long.
                            feedingLastLoop = aligned && distanceValid;
                            Intake.setPower(feedingLastLoop ? 1.0 : 0.0);
                            if (feedingLastLoop) stackBoost(Shoot, baseRpm);
                            else boostArmed = false;
                        }
                        break;
                    case CLOSE_GATE:
                        if (!Gate.isBusy() || stageTimer.milliseconds() >= GATE_MOVE_TIMEOUT_MS) {
                            completed = fedMs >= AUTO_FEED_MS;
                            finishReason = completed ? "completed" : "feed timeout";
                            cancelled = !completed;
                        }
                        break;
                }

                if (now >= nextMovingTelemetry) {
                    nextMovingTelemetry = now + TELEMETRY_INTERVAL_MS;
                    telemetry.addData("Moving auto-shot", stage);
                    telemetry.addData("Tag visible / aligned", "%b / %b", targetVisible, aligned);
                    telemetry.addData("Hive bearing / distance", "%.2f deg / %.2f m", tx, dist);
                    telemetry.addData("Aim target / tolerance (deg)", "%.1f / %.1f", MOVING_AIM_TARGET_X, MOVING_AIM_TOLERANCE_DEG);
                    telemetry.addData("Locked drive heading", "%.1f deg", Math.toDegrees(referenceHeading));
                    telemetry.addData("Shot RPM / feed ms", "%.0f / %.0f", baseRpm, fedMs);
                    telemetry.update();
                }

                if (completed || cancelled) break;
                idle();
            }
        } finally {
            // Always stop shooting and restore normal driving, including on cancel/abort.
            Intake.setPower(0);
            Shoot.setPower(0);
            Shoot.setVelocity(0);
            Shoot.setDirection(DcMotorSimple.Direction.FORWARD);
            shoot_toggle = false;
            boostCount = 0;
            boostArmed = false;
            gateToggleOpen = false;
            if (opModeIsActive() && !isStopRequested()) closeGate(Gate);
            follower.manual(ManualDrive.fieldCentric(0, 0, 0, 0));
            follower.update();
            holding = false;
            stickIdleTimer.reset();
            // botCentric, fieldForwardOffset and reversedField were never modified.
        }
        if (completed) shotCount++;
        mark("Dpad-left moving auto-shot: " + (abortRequested ? "aborted" : finishReason));
    }

    // =====================================================================
    // TELEMETRY SECTIONS
    // =====================================================================
    private void telemetrySystem(VoltageSensor ControlHub_VoltageSensor, double curr_vol, double power_adj) {
        telemetry.addLine("=== SYSTEM ===");
        telemetry.addData("Loop ms / max / Hz", "%.1f / %.1f / %.0f",
                loopMs, maxLoopMs, 1000.0 / Math.max(loopMs, 0.001));
        telemetry.addData("Battery V now / at start", "%.2f / %.2f",
                ControlHub_VoltageSensor.getVoltage(), curr_vol);
        telemetry.addData("power_adj (fixed at start)", "%.2f", power_adj);
        telemetry.addData("Runtime s", "%.1f", getRuntime());
    }

    private void telemetryEvents() {
        telemetry.addLine("=== LAST EVENTS ===");
        telemetry.addData("Last action", "%s (%.1fs ago)", lastAction, getRuntime() - lastActionAt);
        telemetry.addData("Aim ok / tries / last ok", "%d / %d / %b", aimSuccesses, aimAttempts, lastAimSuccess);
        telemetry.addData("Last A-shot dist / rpm cmd", "%.2f / %.0f", lastShotDist, lastShotRpm);
        telemetry.addData("Auto shots fired (A)", "%d", shotCount);
    }

    private void telemetryFlags(long nowMs) {
        telemetry.addLine("=== FLAGS ===");
        telemetry.addData("shoot_toggle / RB held", "%b / %b", shoot_toggle, gamepad1.right_bumper);
        telemetry.addData("gateToggleOpen / zeroState", "%b / %d", gateToggleOpen, manualZeroState);
        telemetry.addData("gate_zeroed", "%b", gate_zeroed);
        telemetry.addData("automatedDrive / follower busy", "%b / %b", automatedDrive, follower.isBusy());
        telemetry.addData("depol", "%b", depol);
        telemetry.addData("positionHold (RS button) / holding", "%b / %b", positionHold, holding);
        telemetry.addData("reversedField (LS button)", "%b", reversedField);
        telemetry.addData("botCentric (X+Y+A+B)", "%b", botCentric);
        telemetry.addData("abort (Start+Back)", "%b", abort);
    }

    private void telemetryDrive(DcMotor FrontLeft, DcMotor FrontRight, DcMotor BackLeft, DcMotor BackRight) {
        Pose pose = follower.pose();
        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("Pose x / y", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading deg / rad", "%.1f / %.3f", Math.toDegrees(pose.heading()), pose.heading());
        telemetry.addData("Sticks LX / LY / RX", "%.2f / %.2f / %.2f",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        telemetry.addData("Drive heading used (deg)", "%.1f", Math.toDegrees(driveHeading()));
        telemetry.addData("Pwr FL/FR/BL/BR", "%.2f / %.2f / %.2f / %.2f",
                FrontLeft.getPower(), FrontRight.getPower(), BackLeft.getPower(), BackRight.getPower());
        telemetry.addData("Pos FL/FR/BL/BR", "%d / %d / %d / %d",
                FrontLeft.getCurrentPosition(), FrontRight.getCurrentPosition(),
                BackLeft.getCurrentPosition(), BackRight.getCurrentPosition());
    }

    private void telemetryShooter(DcMotorEx Shoot) {
        double shootTps = Shoot.getVelocity();
        double nearTps = ftc_fns.convert_rpm_to_tps(ftc_fns.near_shot_shooter_rpm * SHOOTER_SCALE);
        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("Vel tps / rpm", "%.0f / %.0f", shootTps, ftc_fns.convert_tps_to_rpm(shootTps));
        telemetry.addData("Base rpm near", "%.0f", ftc_fns.near_shot_shooter_rpm);
        telemetry.addData("Scale (LB spin-up)", "%.2f", SHOOTER_SCALE);
        telemetry.addData("Table trim / hard cap rpm", "%.0f / %.0f", ftc_fns.shot_rpm_trim, ftc_fns.shot_rpm_hard_cap);
        telemetry.addData("Near target tps / % of target", "%.0f / %.1f%%", nearTps, 100.0 * shootTps / nearTps);
        telemetry.addData("Spin-down threshold tps (80%)", "%.0f", nearTps * 0.8);
        telemetry.addData("Pwr / mode / dir", "%.2f / %s / %s", Shoot.getPower(), Shoot.getMode(), Shoot.getDirection());
    }

    private void telemetryIntake(DcMotor Intake, DcMotorEx intakeEx) {
        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("Pwr / vel / dir", "%.2f / %.0f / %s",
                Intake.getPower(), intakeEx.getVelocity(), Intake.getDirection());
        telemetry.addData("Triggers L(spit) / R(gate toggle)", "%.2f / %.2f", gamepad1.left_trigger, gamepad1.right_trigger);
    }

    private void telemetryGate(DcMotor Gate) {
        int gatePos = Gate.getCurrentPosition();
        int gateTgt = Gate.getTargetPosition();
        telemetry.addLine("=== GATE ===");
        telemetry.addData("Pos / target / error", "%d / %d / %d", gatePos, gateTgt, gateTgt - gatePos);
        telemetry.addData("Pwr / mode / dir / busy", "%.2f / %s / %s / %b",
                Gate.getPower(), Gate.getMode(), Gate.getDirection(), Gate.isBusy());
        telemetry.addData("gate open (past midpoint)", "%b",
                gatePos > (ftc_fns.gate_closed_position + ftc_fns.gate_up_position) / 2);
        telemetry.addData("gate_up_position / move pwr", "%d / %.2f",
                ftc_fns.gate_up_position, ftc_fns.gate_move_power);
    }

    private void telemetryDepollinator(Servo depollinator) {
        telemetry.addData("Depollinator pos", "%.2f", depollinator.getPosition());
    }

    private void telemetryLimelight() {
        telemetry.addLine("=== LIMELIGHT CLUSTER ===");
        telemetry.addData("Alliance", BLUE?"blue":"red");
        telemetry.addData("Cluster ID", lime.getTagID());
        telemetry.addData("Tags detected", lime.getTagCount());
        telemetry.addData("Bearing", "%.2f deg", lime.getxFromTag());
        telemetry.addData("Elevation", "%.2f deg", lime.getyFromTag());
        telemetry.addData("Distance", "%.3f m", lime.getDistance());
        telemetry.addData("Camera position", Arrays.toString(lime.getTagPositionM()));
        telemetry.addData("Target area", lime.getaFromTag());
    }

    private void telemetryButtons() {
        telemetry.addLine("=== BUTTONS ===");
        telemetry.addData("A B X Y", "%b %b %b %b", gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
        telemetry.addData("LB RB Back", "%b %b %b", gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.back);
        telemetry.addData("Dpad U D L R", "%b %b %b %b",
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
    }
}