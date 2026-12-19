package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "teleop-red", group = "TeleOp")
public class tele_red extends tele_base {
    @Override
    protected boolean startBlue() {
        return false;
    }
}