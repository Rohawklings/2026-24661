package org.firstinspires.ftc.teamcode;


import static java.lang.Thread.sleep;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.pedropathing.follower.Follower;
//import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Mecanum TeleOp", group = "TeleOp")
public class MecanumDriveTeleOp extends OpMode {

    static final int GATE_CLOSED_POS = 0;
    static final boolean RED_ALLIANCE=true;
    static final int GATE_OPEN_POS = 150;
    static final double GATE_POWER = 1.0;
    static final double GATE_JOG_POWER = 0.3;

    static final double FLYWHEEL_POWER = 1.0;

    static final long FLYWHEEL_MIN_SPINUP_MS = 1000;
    static final long FLYWHEEL_MAX_SPINUP_MS = 1500;

    static final double INTAKE_POWER = 1.0;
    static final boolean INTAKE_REVERSED = false;
    static final long DEPOL_SPINUP_TIME=3000;
    static final long SHOOT_TIME=1000;

    private DcMotor LBmotor, LUmotor, RBmotor, RUmotor;
    private GoBildaPinpointDriver odo;
    private DcMotor intake;
    private DcMotorEx outtake;
    private DcMotorEx gate;
    Limelight3A limelightA;
    Limelight3A limelightB;
    private Follower follower;
    private Servo depollinator;

    private boolean flywheelOn = false;
    private boolean gateOpen = false;
    private boolean jogging = false;
    private boolean depollinate = false;
    private int gateTarget = GATE_CLOSED_POS;

    private boolean lastA = false, lastB = false, lastLeft = false;

    private long flywheelStartTime = 0;
    private double flywheel_ready_vel = 2000;
    private long depolStart=0;

    private double peakVelocity = 0;
    private int intc=0;
    private double shootStartTime=0;
    private boolean disableIntake=false;

    @Override
    public void init() {

        /*
        limelightA = hardwareMap.get(Limelight3A.class, "limelightA");
        limelightA.setPollRateHz(100);
        limelightA.start();
        limelightA.pipelineSwitch(RED_ALLIANCE? 8:7);
        limelightB = hardwareMap.get(Limelight3A.class, "limelightB");
        limelightB.setPollRateHz(100);
        limelightB.start();
        limelightB.pipelineSwitch(RED_ALLIANCE? 8:7);*/

        LBmotor = hardwareMap.get(DcMotor.class, "LBmotor");
        LUmotor = hardwareMap.get(DcMotor.class, "LUmotor");
        RBmotor = hardwareMap.get(DcMotor.class, "RBmotor");
        RUmotor = hardwareMap.get(DcMotor.class, "RUmotor");
        depollinator= hardwareMap.get(Servo.class, "depop");
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        gate = hardwareMap.get(DcMotorEx.class, "transfer");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        // setup odometry
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        // update to actual values later if these are off
        // probably the most likely to be off right now
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        LBmotor.setDirection(DcMotorSimple.Direction.REVERSE);
        LUmotor.setDirection(DcMotorSimple.Direction.REVERSE);
        RBmotor.setDirection(DcMotorSimple.Direction.FORWARD);
        RUmotor.setDirection(DcMotorSimple.Direction.FORWARD);


        DcMotor[] driveMotors = {LBmotor, LUmotor, RBmotor, RUmotor};
        for (DcMotor m : driveMotors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        gate.setDirection(DcMotorSimple.Direction.FORWARD);
        gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        gate.setTargetPosition(GATE_CLOSED_POS);
        gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        gate.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate.setPower(GATE_POWER);
        telemetry.addLine("Gate must be CLOSED at init.");
        telemetry.addLine("DPAD UP/DOWN = jog gate, DPAD LEFT = set current gate pos as closed");
        telemetry.update();
    }

    @Override
    public void loop() {

        double y = -gamepad1.left_stick_y;

        double x = gamepad1.left_stick_x * 1.1;
        double rx = gamepad1.right_stick_x;
        /*
        LLResult resultA = limelightA.getLatestResult();
        LLResult resultB = limelightB.getLatestResult();
        if ((resultA != null && resultB.isValid())||(resultB != null && resultB.isValid())) {

        } else {
            telemetry.addData("Limelight", "No Targets");
        }*/

        /*
        follower = Constants.create(hardwareMap);
        follower.startTeleOpDrive();
        follower.setTeleOpDrive(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        false // isRobotCentric = false -> Field centric driving
                );

        */
        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        LUmotor.setPower((y + x + rx) / denom);
        LBmotor.setPower((y - x + rx) / denom);
        RUmotor.setPower((y - x - rx) / denom);
        RBmotor.setPower((y + x - rx) / denom);
        odo.update();
        if(gamepad1.xWasPressed()){
            intc++;
        }
        double intakePower = 0.0;
        if (intc%3==1) {
            intakePower = INTAKE_POWER;
        }else if (intc%3==0){
            intakePower=0.0;
        }else if(intc%3==2){
            intakePower=-INTAKE_POWER;
        }
        if(!disableIntake){
            intake.setPower(intakePower);
        }

        boolean a = gamepad1.a;
        if (a && !lastA) {
            flywheelOn = !flywheelOn;
            if (flywheelOn) {
                flywheelStartTime = System.currentTimeMillis();
                peakVelocity = 0;
            }
        }
        lastA = a;
        if(gamepad1.yWasPressed()){
            depollinate=!depollinate;
        }
        outtake.setPower(flywheelOn ? FLYWHEEL_POWER : 0);

        double vel = Math.abs(outtake.getVelocity());
        if (flywheelOn && vel > peakVelocity) peakVelocity = vel;
        boolean flywheelReady = flywheelOn && isFlywheelAtSpeed(vel);
        /*
        if(flywheelReady){
            disableIntake=true;
            gateOpen = true;
            gateTarget = GATE_OPEN_POS;
        }
        double gatePos=transfer.getCurrentPosition();
        if(gatePos<(GATE_OPEN_POS*1.1)&&gatePos>(GATE_OPEN_POS-(GATE_OPEN_POS*0.1))){
            disableIntake=false;
            shootStartTime=System.currentTimeMillis();
        }
        if(!disableIntake&&flywheelReady&&(System.currentTimeMillis()-shootStartTime)>SHOOT_TIME){
            gateOpen=false;
            gateTarget = GATE_CLOSED_POS;
        }*/
        boolean b = gamepad1.b;
        if (b && !lastB) {
            if (gateOpen) {
                gateOpen = false;
                gateTarget = GATE_CLOSED_POS;
            } else if (flywheelReady) {
                gateOpen = true;
                gateTarget = GATE_OPEN_POS;
            }
        }
        lastB = b;

        if (!flywheelOn && gateOpen) {
            gateOpen = false;
            gateTarget = GATE_CLOSED_POS;
        }

        boolean left = gamepad1.dpad_left;
        if (left && !lastLeft) {
            gate.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            gateOpen = false;
            gateTarget = GATE_CLOSED_POS;
            jogging = false;
        }
        lastLeft = left;

        if (gamepad1.dpad_up || gamepad1.dpad_down) {
            jogging = true;
            gate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            gate.setPower(gamepad1.dpad_up ? GATE_JOG_POWER : -GATE_JOG_POWER);
        } else {
            if (jogging) {
                jogging = false;
                gateOpen = false;
                gateTarget = gate.getCurrentPosition();
            }
            gate.setTargetPosition(gateTarget);
            gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            gate.setPower(GATE_POWER);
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

        //range tester
        if(gamepad1.dpadLeftWasPressed()){flywheel_ready_vel+=10;}
        if(gamepad1.dpadRightWasPressed()){flywheel_ready_vel-=10;}
        telemetry.addData("Intake power", intakePower);
        telemetry.addData("Intake state", intc);
        telemetry.addData("Flywheel on / ready", "%b / %b", flywheelOn, flywheelReady);
        telemetry.addData("Flywheel vel / peak", "%.0f / %.0f", vel, peakVelocity);
        telemetry.addData("Gate open", gateOpen);
        telemetry.addData("Depollinator Position", depollinator.getPosition());
        telemetry.addData("Gate pos / target", "%d / %d",
                gate.getCurrentPosition(), gateTarget);
        telemetry.addData("Motor power: ", "LU: %.2f LB: %.2f RU: %.2f RB: %.2f", LUmotor.getPower(), LBmotor.getPower(), RUmotor.getPower(), RBmotor.getPower());
        telemetry.addData("GP VIOLATION", "shit");
        telemetry.addData("Odo",odo.getPosition());
        telemetry.update();
    }

    private boolean isFlywheelAtSpeed(double vel) {
        long elapsed = System.currentTimeMillis() - flywheelStartTime;
        if (elapsed >= FLYWHEEL_MAX_SPINUP_MS) return true;
        if (elapsed < FLYWHEEL_MIN_SPINUP_MS) return false;
        if (flywheel_ready_vel > 0) return vel >= flywheel_ready_vel;
        return peakVelocity > 0 && vel >= 0.95 * peakVelocity;
    }

    @Override
    public void stop() {
        LBmotor.setPower(0);
        LUmotor.setPower(0);
        RBmotor.setPower(0);
        RUmotor.setPower(0);
        intake.setPower(0);
        outtake.setPower(0);
        gate.setPower(0);
        depollinator.setPosition(0);
    }

    private double rpm_to_tps(double rpm) {
        int ticks_per_round = 28;
        return rpm * ticks_per_round / 60;
    }
}

/*


Right Trigger - Intake (A to reverse)
Left Trigger - Outtake (scaled by trigger value) & Transfer
X - Intake (1 press forward, next is back, next is stop)
Y - Depolinatte
B - Gate
A- Fire, press again to cancel/stop
FOR YGS TO DO (DO NOT DELETE THIS COMMENT):
- figure out what works for ygs (the controls, whether yall want to use two drivers, etc)
- states for storing the balls in transfer without shooting
- after limelight is mounted, work out auto-aiming and shooting
    - velocity interpolation for your flywheel is necessary, ask me if you're stuck or unsure
    - may need velocity adjustment for shotoing multiple balls in a row. 
- if yall are going to use 2 limelights, one in the front and the back, figure out how you're going to spin 180
    and reidentify the apriltag in the other limelight so you can shoot. (your ramp/flywheel shoots out the back, so this is a 
    concern of mine)
    - One limelight for one side is ENOUGH if calibrated correctly
- Pedro Pathing setup (ASAP, ask me if you have problems, I had a TON last year)
- If yall need help with servos (the pollen something), i can also help 
FRANCAIS
212 470 2128
www.elitefrenchtutoring.com
*/
