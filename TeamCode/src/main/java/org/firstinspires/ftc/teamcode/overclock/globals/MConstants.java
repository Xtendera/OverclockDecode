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

    public static final long MAX_SHOOTER_TPS = (28*4000)/ 60;

    public static final double intakePower = 1d;

}
