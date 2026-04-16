package org.firstinspires.ftc.teamcode.overclock.globals;

// Provides some utility functions used in a variety of scenarios
public class Util {

    // Check weather the source is near target based on threshold
    public static boolean thres(Number source, Number target, Number threshold) {
        return Math.abs(source.doubleValue() - target.doubleValue()) <= threshold.doubleValue();
    }
}
