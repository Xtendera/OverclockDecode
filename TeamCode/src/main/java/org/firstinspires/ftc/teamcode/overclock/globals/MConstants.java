package org.firstinspires.ftc.teamcode.overclock.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.geometry.Pose;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

// Defines a set of globally-accessible constants and variables used by both Autonomous and TeleOP
@Configurable
public class MConstants {

    // Turret
    public static final double TURRET_KP = 1702.68449197861 / (2 * Math.PI);
    // Goal position for the red side
    public static final Pose RED_GOAL_POS = new Pose(20, 90);
    public static final Pose BLUE_GOAL_POS = new Pose(125f, 90);
    // Shooter offset from the center of the robot
    public static final Pose SHOOTER_OFFSET = new Pose(1.7135d, 2.252d);
    // Shooter Bang-Bang Threshold
    public static final double SHOOTER_TPS_THRESHOLD = 60;
    // Velocity, hood, and time look-up tables for the shooter
    public static final ArrayList<Map.Entry<Double, Double>> velTable = new ArrayList<>(
            List.of(
                    Map.entry(20.6d, 500.3d),
                    Map.entry(38.6, 507.6),
                    Map.entry(43.5d, 650.4d),
                    Map.entry(53.5, 679.0),
                    Map.entry(58.3, 687.5),
                    Map.entry(60.5d, 780.6d),
                    Map.entry(78.0, 889.1),
                    Map.entry(82.0d, 864.1d),
                    Map.entry(90.0d, 962.5d),
                    Map.entry(91.2,897.9),
                    Map.entry(93.7d, 962.4d),
                    Map.entry(105.3d, 1070.4d),
                    Map.entry(110.3d, 1055.1d),
                    Map.entry(137.6d, 1192.1d)
//                    Map.entry(109.4d, 1277.3d),
//                    Map.entry(122.0d, 1316.9d),
//                    Map.entry(133.3d, 1401.8d),
//                    Map.entry(137.9d, 1472.0d),
//                    Map.entry(142.8d, 1481.9d),
//                    Map.entry(153.2d, 1520.4d),
//                    Map.entry(163.2d, 1540.4d)
            )
    );
    public static final ArrayList<Map.Entry<Double, Double>> hoodTable = new ArrayList<>(
            List.of(
                    Map.entry(20.6d, 0.8717d),
                    Map.entry(38.6, 0.86),
                    Map.entry(43.4d, 0.8644d),
                    Map.entry(53.5,0.87),
                    Map.entry(58.3, 0.86),
                    Map.entry(60.4d, 0.82d),
                    Map.entry(78.0, 0.87),
                    Map.entry(81.9d, 0.7544d),
                    Map.entry(90.0d, 0.7544d),
                    Map.entry(91.2d, 0.87d),
                    Map.entry(94d, 0.7544d),
                    Map.entry(105d, 0.7544d),
                    Map.entry(110d, 0.7544d),
                    Map.entry(137.6d, 0.7544d)

//                    Map.entry(81.9d, 0.7544d),
//                    Map.entry(90.1d, 0.7539d),
//                    Map.entry(98.4d, 0.7517d),
//                    Map.entry(109.4d, 0.7189d),
//                    Map.entry(122.0d, 0.7189d),
//                    Map.entry(133.3d, 0.6778d),
//                    Map.entry(137.9d, 0.6606d),
//                    Map.entry(142.8d, 0.6606d),
//                    Map.entry(153.2d, 0.6650d),
//                    Map.entry(163.2d, 0.6750d)

            )
    );
    public static final ArrayList<Map.Entry<Double, Double>> timeTable = new ArrayList<>(
            java.util.Arrays.asList(
                    new java.util.AbstractMap.SimpleEntry<>(60.418d, 0.52d),
                    new java.util.AbstractMap.SimpleEntry<>(75.217d, 0.66d),
                    new java.util.AbstractMap.SimpleEntry<>(85.34d, 0.74d),
                    new java.util.AbstractMap.SimpleEntry<>(86.529d, 0.64d),
                    new java.util.AbstractMap.SimpleEntry<>(101.752d, 0.75d),
                    new java.util.AbstractMap.SimpleEntry<>(126.57d, 0.72d),
                    new java.util.AbstractMap.SimpleEntry<>(137.02d, 0.71d),
                    new java.util.AbstractMap.SimpleEntry<>(147.76d, 0.728d),
                    new java.util.AbstractMap.SimpleEntry<>(159.31d, 0.752d)
//                    new java.util.AbstractMap.SimpleEntry<>(122.233d, 0.77d),
//                    new java.util.AbstractMap.SimpleEntry<>(143.94d, 0.735d) //.875
            )
    );
    // SOTM Acceleration Filter Constant
    public static final double LOWPASS_ACCEL_A = 0.01f;

    // SOTM Angular Velocity Filter Constant
    public static final double LOWPASS_ANGULAR_VEL = 0.02f;

    // Gate Constants
    public static final double GATE_OPEN = 0.72f;

    public static final double GATE_CLOSE = 1.0f;
    public static final double INTAKE_POWER = 1d;
    public static final double KICKER_POWER = 1d;
    // Sensor Thresholds
    public static final double INTAKE_SENSOR_THRESH = 6.0f;
    public static final double GATE_BLUE_THRESH = 200;
    public static final double MID_BLUE_THRESH = 180;
    public static OpModeType OP_MODE_TYPE;
    public static AllianceColor ALLIANCE_COLOR = AllianceColor.BLUE;
    // Current (raw) robot pose used to transfer autonomous and TeleOP information
    public static Pose robotPos;
    // Kalman-Filtered position when we fuse odometry and April Tag data
    public static Pose correctedPos;
    // Specifies if we should reset our LED sensor cache
    public static boolean resetCache = false;
    // LimeLight Swivel Constants
    public static double SWIVEL_FIELD = 0.48f;
    public static double SWIVEL_TAG = 0.62f;
    // Ejector Constants
    public static double EJECTOR_OUT = 0.0;
    public static double EJECTOR_IN = 0.5;
    public static double RAMP_DOWN_TICKS = 200.0d;
    // Turret Constants
    public static PIDFCoefficients TURRET_COEFFICIENTS = new PIDFCoefficients(0.007d, 0.00d, 0.0f, 0.0d);
    public static double TURRET_KS = 0.0f;
    public static double TURRET_KV = 0.0f;
    public static double SHOOTER_BANG_THRESHOLD = 15;
    public static double SHOOTER_BANG_NEG_THRESHOLD = 120;

    // TIPPER
    public static double TIPPER_CLOSED = 0.0f;
    public static double TIPPER_OPEN = 0.0f;

    // Returns current goal pose based on side
    public static Pose goalPose() {
        if (ALLIANCE_COLOR == AllianceColor.RED) {
            return RED_GOAL_POS;
        } else {
            return BLUE_GOAL_POS;
        }
    }

    // These Enums and variables give information about the current environment
    public enum OpModeType {
        AUTO,
        TELEOP
    }

    public enum AllianceColor {
        RED,
        BLUE
    }
}
