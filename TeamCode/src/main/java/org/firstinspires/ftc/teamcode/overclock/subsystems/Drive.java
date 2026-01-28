package org.firstinspires.ftc.teamcode.overclock.subsystems;

import static com.seattlesolvers.solverslib.purepursuit.PurePursuitUtil.angleWrap;

import com.pedropathing.control.KalmanFilter;
import com.pedropathing.control.KalmanFilterParameters;
import com.pedropathing.geometry.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Drive extends SubsystemBase {
    private final MConstants.AllianceColor poseOrigin = MConstants.AllianceColor.RED; // This defines which side all coordinates are created on.

    private final Robot robot = Robot.getInstance();

    // Global Positions: to be used in multiple programs.
    public final Pose start = pos(80, 9, Math.toRadians(90));

    public class FarFar9 {
        public final Pose start = pos(104,8, Math.toRadians(0));
        public final Pose preLoad1ControlPoint = pos(92, 25);
        public final Pose preLoad1 = pos(99, 37.5, Math.toRadians(0));
        public final Pose postLoad1 = pos(127, 37.5, Math.toRadians(0));
    }

//    public final FarFar9 farFar9 = new FarFar9();

    public class CloseGateInf {
        public final Pose start = pos(126, 120, Math.toRadians(37));
        public final Pose shootPreload = pos(100, 93, Math.toRadians(20));

        public final Pose loadMidControl1 = pos(80, 54);
        public final Pose loadMid = pos(125, 60, Math.toRadians(0));
        public final Pose shootMidControl1 = pos(92, 60);

        public final Pose shoot = pos(92, 83, Math.toRadians(0));

        public final Pose gateControl1 = pos(104, 66);
        public final Pose gate = pos(132, 60, Math.toRadians(37));

    }

    public final CloseGateInf closeGateInf = new CloseGateInf();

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

    KalmanFilter kfX;
    KalmanFilter kfY;
    KalmanFilter kfHeading;

    KalmanFilterParameters odoParams =
            new KalmanFilterParameters(
                    0.01,   // modelCovariance (odometry noise)
                    0.1     // dataCovariance (AprilTag noise)
            );

    double lastOdoX;
    double lastOdoY;
    double lastOdoHeading;

    public Drive() {
//        kfX = new KalmanFilter(odoParams);
//        kfY = new KalmanFilter(odoParams);
//        kfHeading = new KalmanFilter(odoParams);
//
//        lastOdoX = MConstants.robotPos.getX();
//        lastOdoY = MConstants.robotPos.getY();
//        lastOdoHeading = MConstants.robotPos.getHeading();
    }

//    @Override
//    public void periodic() {
        // 7.5 forward, 25 deg from vertical, 0.8 in away from motor
//        double dx = MConstants.robotPos.getX() - lastOdoX; // odoX - lastOdoX
//        double dy = MConstants.robotPos.getY() - lastOdoY;
//        double dHeading = angleWrap(MConstants.robotPos.getHeading() - lastOdoHeading);
//
//        kfX.update(dx, kfX.getState());
//        kfY.update(dy, kfY.getState());
//        kfHeading.update(dHeading, kfHeading.getState());
//
//        lastOdoX = MConstants.robotPos.getX();
//        lastOdoY = MConstants.robotPos.getY();
//
//        double fusedX = kfX.getState();
//        double fusedY = kfY.getState();
//        double fusedHeading = kfHeading.getState();
//        MConstants.robotPos = new Pose(fusedX, fusedY, fusedHeading);
//    }

}
