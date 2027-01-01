package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;

/**
 * Makes "outtake" and "outtake2" behave like one DcMotorEx.
 * Every set... call goes to both motors; every reading comes from "outtake".
 */
public class DualShooter {
    // true = outtake2 is mounted mirrored, so it has to turn the opposite way.
    // Set to false if both motors should turn the same way. A wrong value makes them fight!
    static final boolean OUTTAKE2_OPPOSITE = true;

    public static DcMotorEx create(HardwareMap hardwareMap) {
        DcMotorEx first = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotorEx second = hardwareMap.get(DcMotorEx.class, "outtake2");
        second.setDirection(direction(DcMotorSimple.Direction.FORWARD));

        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    try {
                        if (method.getName().startsWith("set")) {
                            Object[] secondArgs = args;
                            if (method.getName().equals("setDirection")) {
                                secondArgs = new Object[]{direction((DcMotorSimple.Direction) args[0])};
                            }
                            method.invoke(second, secondArgs);
                        }
                        return method.invoke(first, args);
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    }
                }); //newcommitlol
    }

    /** The direction outtake2 needs when outtake is set to d. */
    private static DcMotorSimple.Direction direction(DcMotorSimple.Direction d) {
        if (!OUTTAKE2_OPPOSITE) return d;
        return d == DcMotorSimple.Direction.FORWARD
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD;
    }
}