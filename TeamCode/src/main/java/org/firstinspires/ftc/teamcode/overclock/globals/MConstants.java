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

    public enum MotifPattern {
        PPG,
        PGP,
        GPP
    }

    public static OpModeType OP_MODE_TYPE;
    public static AllianceColor ALLIANCE_COLOR = AllianceColor.BLUE;
    public static MotifPattern PATTERN = MotifPattern.PPG;

    public static Pose robotPos;

    // In revolutions per minute
    public static double toTPS(long RPM) {
        return (double) (28 * RPM) / 60;
    }
    public static long toRPM(double TPS) {
        return (long) (60 * TPS) / 28;
    }

    // Turret
    public static final double TURRET_KP =  1702.784492f/(2 * Math.PI);
    public static final Pose GOAL_POS = new Pose(134, 138);

    // Shooter
    public static final double FLYWHEEL_FF = 0.65f; // Flywheel base ball time
    public static final PIDFCoefficients SHOOTER_COEFF = new PIDFCoefficients(0.008d, 0.00d, 0.0d, 0.0d);
    public static final PIDFCoefficients TURRET_COEFF = new PIDFCoefficients(0.007d, 0.00d, 0.0004d, 0.0d);
    public static final double SHOOTER_KS = 0.01d;
    public static final double SHOOTER_KV = 0.00048d;

    public static final double MAX_SHOOTER_TPS = toTPS(6000);
    public static final double IDLE_SHOOTER_TPS = toTPS(1600);
    public static final double CORNER_SHOOTER_TPS = toTPS(2420);
    public static final double FREE_THROW_SHOOTER_TPS = toTPS(2415);
    public static final double JUMPER_SHOOTER_TPS = toTPS(2460);
    public static final double DUNK_SHOOTER_TPS = toTPS(2100);
    public static final double S3_SHOOTER_TPS = toTPS(3030); // 98,35
    public static final double MIDTOWN_SHOOTER_TPS = toTPS(3080);
    public static final double DOWNTOWN_SHOOTER_TPS = toTPS(3190);
    public static final double SHOOTER_TPS_THRESHOLD = 30; // 75 if 2 slow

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
