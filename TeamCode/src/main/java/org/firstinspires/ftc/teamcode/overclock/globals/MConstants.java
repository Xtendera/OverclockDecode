package org.firstinspires.ftc.teamcode.overclock.globals;

public class MConstants {
    public enum OpModeType {
        AUTO,
        TELEOP
    }
    public enum AllianceColor {
        RED,
        BLUE
    }

    public static OpModeType OP_MODE_TYPE;
    public static AllianceColor ALLIANCE_COLOR = AllianceColor.BLUE;

    // Shooter
    private static final long MAX_SHOOTER_RPM = 2000; // In revolutions per minute
    public static final long MAX_SHOOTER_TPS = (28*MAX_SHOOTER_RPM)/ 60; // Don't modify; this is to convert RPM -> TPS
    public static final long SHOOTER_TPS_THRESHOLD = 100; // In ticks per second

    // Flipper
    public static final double FLIPPER_UP = 0.5f;
    public static final double FLIPPER_DOWN = 0.8f;

    public static final double intakePower = 1d;

}
