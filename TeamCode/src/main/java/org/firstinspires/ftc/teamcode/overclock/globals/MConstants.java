package org.firstinspires.ftc.teamcode.overclock.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Configurable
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
    public static final double TURRET_KP =  1217.7093425605536332179930795848/(2 * Math.PI);
    public static final Pose GOAL_POS = new Pose(139, 138); // 134 138

    public static final Pose SHOOTER_OFFSET = new Pose(1.7135d, 2.252d);

    // Shooter

    public static PIDFCoefficients TURRET_COEFF = new PIDFCoefficients(0.005d, 0.00d, 0.0005d, 0.0d);
    public static double SHOOTER_P = 0.005d;

    // kS: 0.044, kV: 0.000345, p: 0.01
    public static double SHOOTER_KS = 0.12d;
    public static double SHOOTER_KV = 0.00041d;

    public static double FLYWHEEL_FF = 0.72f; // Flywheel base ball time

    public static final double MAX_SHOOTER_TPS = toTPS(6000);
    public static final double IDLE_SHOOTER_TPS = toTPS(1600);
    public static final double CORNER_SHOOTER_TPS = toTPS(2420);
    public static final double FREE_THROW_SHOOTER_TPS = toTPS(2415);
    public static final double JUMPER_SHOOTER_TPS = toTPS(2460);
    public static final double DUNK_SHOOTER_TPS = toTPS(2100);
    public static final double S3_SHOOTER_TPS = toTPS(3030); // 98,35
    public static final double MIDTOWN_SHOOTER_TPS = toTPS(3080);
    public static final double DOWNTOWN_SHOOTER_TPS = toTPS(3190);
    public static final double SHOOTER_TPS_THRESHOLD = 30; // 30
    public static double SHOOTER_BANG_THRESHOLD = 15; // 30

    public static final long TURRET_POS_THRESHOLD = 10;

    public static final double RAPID_SHOOT_MAX = 90.0f;

    // Gate
    public static final double GATE_OPEN = 0.72f;
    public static final double GATE_CLOSE = 1.0f;

    public static final double INTAKE_POWER = 1d;
    public static final double KICKER_POWER = 1d;

    public static final double FAR_INTAKE_POWER = 1.0d; // 0.6
    public static final double FAR_KICKER_POWER = 1.0d;

    // Hood
    public static final double JUMPER_HOOD = 0.43f;
    public static final double DUNK_HOOD = 0.37f;
    public static final double S3_HOOD = 0.46f;

}
