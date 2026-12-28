package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

/** Logs robot data to /sdcard/FIRST/robot_log.csv about 10 times a second on its own thread. */
/** controls be logitech button then all letter buttons then y to erase*/
/** go to connect your laptop to the Control Hub, open Android Studio's Device Explorer, go to sdcard/FIRST, and save robot_log.csv */
public class TelemetryCsv {
    static final long PERIOD_MS = 100;
    static final String HEADER = "date_time,opmode,event,state,battery_v,x,y,heading_deg,"
            + "fl_pwr,fr_pwr,bl_pwr,br_pwr,fl_pos,fr_pos,bl_pos,br_pos,"
            + "shooter_rpm,shooter_pwr,shooter_dir,intake_pwr,intake_vel,"
            + "gate_pos,gate_target,gate_pwr,gate_mode,depop1,depop2,"
            + "tag_count,tag_id,bearing,elevation,distance_m,area,camera_pos,"
            + "lx,ly,rx,lt,rt,buttons";

    public volatile String state = "";   // extra info set by the OpMode

    private final File file = new File(Environment.getExternalStorageDirectory(), "FIRST/robot_log.csv");
    private final SimpleDateFormat clock = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", Locale.US);
    private final LinearOpMode op;
    private final String name;
    private final Follower follower;
    private final Limelight lime;
    private final DcMotor fl, fr, bl, br, intake, gate;
    private final DcMotorEx shoot;
    private final Servo depop1, depop2;
    private final VoltageSensor battery;
    private BufferedWriter out;
    private Thread thread;

    public TelemetryCsv(LinearOpMode op, String name, Follower follower, Limelight lime) {
        this.op = op;
        this.name = name;
        this.follower = follower;
        this.lime = lime;
        fl = op.hardwareMap.get(DcMotor.class, "LUmotor");
        fr = op.hardwareMap.get(DcMotor.class, "RUmotor");
        bl = op.hardwareMap.get(DcMotor.class, "LBmotor");
        br = op.hardwareMap.get(DcMotor.class, "RBmotor");
        shoot = op.hardwareMap.get(DcMotorEx.class, "outtake");
        intake = op.hardwareMap.get(DcMotor.class, "intake");
        gate = op.hardwareMap.get(DcMotor.class, "transfer");
        depop1 = op.hardwareMap.get(Servo.class, "depop");
        depop2 = op.hardwareMap.get(Servo.class, "depop2");
        battery = op.hardwareMap.get(VoltageSensor.class, "Control Hub");
    }

    public void start() {
        open(true);
        thread = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !op.isStopRequested()) {
                event("");
                try { Thread.sleep(PERIOD_MS); } catch (InterruptedException e) { break; }
            }
            closeFile();
        });
        thread.start();
    }

    private synchronized void open(boolean append) {
        try {
            file.getParentFile().mkdirs();
            boolean needHeader = !append || file.length() == 0;
            out = new BufferedWriter(new FileWriter(file, append));
            if (needHeader) {
                out.write(HEADER);
                out.newLine();
                out.flush();
            }
        } catch (IOException e) {
            out = null;   // logging is off, the robot keeps running
        }
    }

    /** Writes one row. Pass "" for a normal sample. */
    public synchronized void event(String what) {
        if (out == null) return;
        try {
            Pose p = follower.pose();
            Gamepad g = op.gamepad1;
            String buttons = (g.a ? "A " : "") + (g.b ? "B " : "") + (g.x ? "X " : "") + (g.y ? "Y " : "")
                    + (g.left_bumper ? "LB " : "") + (g.right_bumper ? "RB " : "")
                    + (g.dpad_up ? "UP " : "") + (g.dpad_down ? "DOWN " : "")
                    + (g.dpad_left ? "LEFT " : "") + (g.dpad_right ? "RIGHT " : "")
                    + (g.back ? "BACK " : "") + (g.start ? "START " : "") + (g.guide ? "GUIDE" : "");
            Object[] row = {
                    clock.format(new Date()), name, what, state, battery.getVoltage(),
                    p.x(), p.y(), Math.toDegrees(p.heading()),
                    fl.getPower(), fr.getPower(), bl.getPower(), br.getPower(),
                    fl.getCurrentPosition(), fr.getCurrentPosition(),
                    bl.getCurrentPosition(), br.getCurrentPosition(),
                    shoot.getVelocity() / 28 * 60, shoot.getPower(), shoot.getDirection(),
                    intake.getPower(), ((DcMotorEx) intake).getVelocity(),
                    gate.getCurrentPosition(), gate.getTargetPosition(), gate.getPower(), gate.getMode(),
                    depop1.getPosition(), depop2.getPosition(),
                    lime.getTagCount(), lime.getTagID(), lime.getxFromTag(), lime.getyFromTag(),
                    lime.getDistance(), lime.getaFromTag(), Arrays.toString(lime.getTagPositionM()),
                    g.left_stick_x, g.left_stick_y, g.right_stick_x, g.left_trigger, g.right_trigger,
                    buttons
            };
            StringBuilder line = new StringBuilder();
            for (Object value : row) {
                if (line.length() > 0) line.append(',');
                line.append('"').append(String.valueOf(value).replace("\"", "'")).append('"');
            }
            out.write(line.toString());
            out.newLine();
            out.flush();
        } catch (IOException | RuntimeException e) {
            // skip this row; logging must never crash the robot
        }
    }

    /** Erases every logged row and starts again with just the header. */
    public synchronized boolean clear() {
        closeFile();
        open(false);
        return out != null;
    }

    private synchronized void closeFile() {
        if (out == null) return;
        try { out.close(); } catch (IOException ignored) { }
        out = null;
    }

    public void close() {
        if (thread != null) thread.interrupt();
        closeFile();
    }
}