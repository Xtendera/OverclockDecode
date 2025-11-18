package org.firstinspires.ftc.teamcode.overclock.globals;

public class Util {
    public static boolean thres(Number source, Number target, Number threshold) {
        return Math.abs(source.doubleValue() - target.doubleValue()) <= threshold.doubleValue();
    }
}
