package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;

public class Drive extends SubsystemBase {
    private final MConstants.AllianceColor poseOrigin = MConstants.AllianceColor.RED; // This defines which side all coordinates are created on.

    // Global Positions: to be used in multiple programs.
    public final Pose start = pos(80, 9, Math.toRadians(90));
    public final Pose jumper = pos(72, 83, Math.toRadians(43.5));
    public final Pose freeThrow = pos(88, 75, Math.toRadians(90));
    public final Pose dunk = pos(91, 109, Math.toRadians(34));
    public final Pose s3 = pos(85, 17, Math.toRadians(69));
    public final Pose midtown = pos(65.2, 13);
    public final Pose downtown = pos(43, 9);
    public final Pose corner = pos(57, 131, Math.toRadians(5));
    public final Pose park = pos(39, 33, Math.toRadians(90));

    public class FarFar9 {
        public final Pose start = pos(104,8, Math.toRadians(0));
        public final Pose preLoad1ControlPoint = pos(92, 25);
        public final Pose preLoad1 = pos(99, 37.5, Math.toRadians(0));
        public final Pose postLoad1 = pos(127, 37.5, Math.toRadians(0));
    }

//    public final FarFar9 farFar9 = new FarFar9();

    private Pose pos(double x, double y, double heading) {
        Pose pose = new Pose(x, y, heading);
        if (poseOrigin != MConstants.ALLIANCE_COLOR) {
            return pose.mirror();
        }
        return pose;
    }

    private Pose pos(double x, double y) {
        return pos(x, y, 0);
    }
    private Pose pos() {
        return pos(0, 0, 0);
    }

}
