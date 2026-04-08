package org.firstinspires.ftc.teamcode.overclock.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.geometry.Pose;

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
    public static Pose correctedPos;

    public static boolean resetCache = false;

    // In revolutions per minute
    public static double toTPS(long RPM) {
        return (double) (28 * RPM) / 60;
    }
    public static long toRPM(double TPS) {
        return (long) (60 * TPS) / 28;
    }

    // Swivel
    public static double SWIVEL_FIELD = 0.48f;
    public static double SWIVEL_TAG = 0.62f;

    public static double EJECTOR_OUT = 0.0;
    public static double EJECTOR_IN = 0.5;



    // Turret
    public static final double TURRET_KP =  1702.68449197861/(2 * Math.PI);

    public static Pose goalPose() {
//        return ALLIANCE_COLOR == AllianceColor.RED ? RED_GOAL_POS : BLUE_GOAL_POS;
        return Robot.getInstance().fromRed(RED_GOAL_POS);
    }
    public static final Pose RED_GOAL_POS = new Pose(138, 137);
    public static final Pose BLUE_GOAL_POS = new Pose(3.5, 137);

    public static final Pose SHOOTER_OFFSET = new Pose(1.7135d, 2.252d);

    // Shooter

//    public static PIDFCoefficients TURRET_COEFF = new PIDFCoefficients(0.0d, 0.00d, 0.00d, 0.0d);

    public static double SHOOTER_KS = 0.043d;
    public static double SHOOTER_KV = 0.000351;
//    public static PIDFCoefficients SHOOTER_COEFF = new PIDFCoefficients(0.0d, 0.0d, 0.0d, 0.0d);

    public static PIDFCoefficients TURRET_COEFF = new PIDFCoefficients(0.005d, 0.00d, 0.000007f, 0.0d);
    public static double TURRET_KS = 0.0f;
    public static double TURRET_KV = 0.0f;
//    public static PIDFCoefficients TURRET_VEL_COEFF = new PIDFCoefficients(0.0d, 0.00d, 0.0f, 0.0d);

//    public static com.qualcomm.robotcore.hardware.PIDFCoefficients TURRET_DEF_VEL_COEFF = new com.qualcomm.robotcore.hardware.PIDFCoefficients(10.0f, 0.0f, 0.0f, 0.0f);
//    public static com.qualcomm.robotcore.hardware.PIDFCoefficients TURRET_DEF_COEFF = new com.qualcomm.robotcore.hardware.PIDFCoefficients(10.0f, 0.0f, 0.0f, 0.0f);

    public static final double SHOOTER_TPS_THRESHOLD = 60; // 30
    public static double SHOOTER_BANG_THRESHOLD = 15; // 30

    // Gate
    public static final double GATE_OPEN = 0.72f;
    public static final double GATE_CLOSE = 1.0f;

    public static final double INTAKE_POWER = 1d;
    public static final double KICKER_POWER = 1d;

    public static final double FAR_INTAKE_POWER = 1.0d; // 0.6
    public static final double FAR_KICKER_POWER = 1.0d;

    // All in inches
//    public static final double GATE_SENSOR_THRES = 1.0f; //2
//    public static final double MID_SENSOR_THRES = 1.0f; //1.9
    public static final double INTAKE_SENSOR_THRES = 6.0f;

    public static final double GATE_BLUE_THRES = 200;
    public static final double MID_BLUE_THRES = 180;

    public static final double LOWPASS_VELOCITY_A = 0.1f;
    public static final double LOWPASS_ACCEL_A = 0.01f;
}
