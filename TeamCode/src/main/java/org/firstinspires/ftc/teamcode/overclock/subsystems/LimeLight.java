package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.ftc.InvertedFTCCoordinates;
import com.pedropathing.ftc.PoseConverter;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class LimeLight extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    public Boolean isTracking = false;
    public Pose3D rawPose;
    public Pose MT1Pose = new Pose();
    public Pose MT2Pose = new Pose();

//    private double wrapAngle(double angle) {
//        double newAngle = Math.abs(angle);
//        while (newAngle > 2 * Math.PI) {
//            newAngle -= 2 * Math.PI;
//        }
//
//    }


    public void updatePos(double heading) {
        robot.ll.updateRobotOrientation(Math.toDegrees(heading) + 90);
        LLResult result = robot.ll.getLatestResult();
        isTracking = false;
        if (result != null) {
            if (result.isValid()) {
                isTracking = true;
                Pose3D botpose_MT1 = result.getBotpose();
                Pose3D botpose = result.getBotpose_MT2();
                rawPose = botpose;
//                Pose2D botpose2D = new Pose2D(botpose.getPosition().unit, botpose.getPosition().x, botpose.getPosition().y, AngleUnit.DEGREES, botpose.getOrientation().getYaw(AngleUnit.DEGREES));
//                Pose ftcStandard = PoseConverter.pose2DToPose(botpose2D, InvertedFTCCoordinates.INSTANCE);
//                MT2Pose = ftcStandard.getAsCoordinateSystem(PedroCoordinates.INSTANCE);
                MT1Pose = new Pose(botpose_MT1.getPosition().toUnit(DistanceUnit.INCH).y + 72, (-botpose_MT1.getPosition().toUnit(DistanceUnit.INCH).x) + 72, botpose_MT1.getOrientation().getYaw(AngleUnit.RADIANS) - 0.5 * Math.PI);
                MT2Pose = new Pose(botpose.getPosition().toUnit(DistanceUnit.INCH).y + 72, (-botpose.getPosition().toUnit(DistanceUnit.INCH).x) + 72, botpose.getOrientation().getYaw(AngleUnit.RADIANS) - 0.5 * Math.PI);
            }
        }
    }
}
