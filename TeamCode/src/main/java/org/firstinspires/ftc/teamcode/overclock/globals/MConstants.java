package org.firstinspires.ftc.teamcode.overclock.globals;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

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

    public static Pose robotPos;

    // In revolutions per minute
    public static long toTPS(long RPM) {
        return (28*RPM) / 60;
    }

    // Turret
    public static final double TURRET_KP =  1702.784492f/(2 * Math.PI);
    public static final Pose GOAL_POS = new Pose(134, 138);

    // Shooter
    public static final PIDFCoefficients SHOOTER_COEFF = new PIDFCoefficients(0.01d, 0.00d, 0.0d, 0.00052d);
    public static final long MAX_SHOOTER_TPS = toTPS(6000);
    public static final long IDLE_SHOOTER_TPS = toTPS(1600);
    public static final long CORNER_SHOOTER_TPS = toTPS(2420);
    public static final long FREE_THROW_SHOOTER_TPS = toTPS(2415);
    public static final long JUMPER_SHOOTER_TPS = toTPS(2460);
    public static final long DUNK_SHOOTER_TPS = toTPS(2100);
    public static final long S3_SHOOTER_TPS = toTPS(3030); // 98,35
    public static final long MIDTOWN_SHOOTER_TPS = toTPS(3080);
    public static final long DOWNTOWN_SHOOTER_TPS = toTPS(3190);
    public static final long SHOOTER_TPS_THRESHOLD = 30; // 75 if 2 slow

    // Flipper
    public static final double FLIPPER_UP = 0.5f;
    public static final double FLIPPER_HOLD = 0.75f;
    public static final double FLIPPER_DOWN = 0.8f;

    public static final double intakePower = 1d;

    // Hood
    public static final double JUMPER_HOOD = 0.43f;
    public static final double DUNK_HOOD = 0.37f;
    public static final double S3_HOOD = 0.46f;

}
