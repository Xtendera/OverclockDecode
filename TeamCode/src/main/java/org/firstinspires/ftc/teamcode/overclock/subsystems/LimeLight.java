package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.ftc.InvertedFTCCoordinates;
import com.pedropathing.ftc.PoseConverter;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

import java.util.List;

public class LimeLight extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    public Boolean isTracking = false;
    public Pose3D rawPose;
    public Pose MT1Pose = new Pose();
    public Pose MT2Pose = new Pose();

    public List<LLResultTypes.DetectorResult> currDetections;

    LLStates state = LLStates.FIELD;

    public enum LLStates {
        TAG,
        FIELD
    }

    public LLStates getState() {
        return state;
    }

    public void switchState(LLStates newState) {
        if (newState == LLStates.TAG) {
            robot.ll.pipelineSwitch(0);
//            robot.swivel.set(MConstants.SWIVEL_TAG);
        } else if (newState == LLStates.FIELD) {
            robot.ll.pipelineSwitch(2);
//            robot.swivel.set(MConstants.SWIVEL_TAG);
        }

        state = newState;
    }

    public void update() {
        if (state == LLStates.TAG) {
            updatePos(MConstants.robotPos.getHeading());
        } else if (state == LLStates.FIELD) {
            updateFieldBall();
        }
    }

    void updateFieldBall() {
//        LLResult result = robot.ll.getLatestResult();
//        double[] output = result.getPythonOutput();
        // output[0] = id, output[1] = rawArtifacts, output[2] = filteredArtifacts

//        currDetections = result.getDetectorResults();
//        for (LLResultTypes.DetectorResult detection : detections) {
//            String className = detection.getClassName(); // What was detected
//            double x = detection.getTargetXDegrees(); // Where it is (left-right)
//            double y = detection.getTargetYDegrees(); // Where it is (up-down)
////            telemetry.addData(className, "at (" + x + ", " + y + ") degrees");
//        }
    }

     void updatePos(double heading) {
        robot.ll.updateRobotOrientation(Math.toDegrees(heading) + 90);
        LLResult result = robot.ll.getLatestResult();
        isTracking = false;
        if (result != null) {
            if (result.isValid()) {
                isTracking = true;
                Pose3D botpose_MT1 = result.getBotpose();
                Pose3D botpose = result.getBotpose_MT2();
                rawPose = botpose;
                MT1Pose = new Pose(botpose_MT1.getPosition().toUnit(DistanceUnit.INCH).y + 72, (-botpose_MT1.getPosition().toUnit(DistanceUnit.INCH).x) + 72, botpose_MT1.getOrientation().getYaw(AngleUnit.RADIANS) - 0.5 * Math.PI);
                MT2Pose = new Pose(botpose.getPosition().toUnit(DistanceUnit.INCH).y + 72, (-botpose.getPosition().toUnit(DistanceUnit.INCH).x) + 72, botpose.getOrientation().getYaw(AngleUnit.RADIANS) - 0.5 * Math.PI);
            }
        }
    }
}
