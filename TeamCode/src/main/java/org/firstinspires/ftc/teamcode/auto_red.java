package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto RED - forward, aim, shoot", group = "Auto")
public class auto_red extends auto_base {
    @Override protected boolean isBlue() { return false; }
}