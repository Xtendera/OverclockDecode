package org.firstinspires.ftc.teamcode.overclock.subsystems;

import android.util.Size;

import com.pedropathing.ftc.InvertedFTCCoordinates;
import com.pedropathing.ftc.PoseConverter;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.geometry.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class AprilTag extends SubsystemBase {
    private static AprilTag instance;
    public static AprilTag getInstance() {
        if (instance == null) {
            instance = new AprilTag();
        }
        return instance;
    }
    private static final boolean USE_WEBCAM = true;

    public Pose aprilPose = new Pose();


//    public Pose pedroPose;

    public boolean isTracking = false;

    public Pose3D rawPose = new Pose3D(new Position(), new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0));

    // 444.1/2 - 36.7777
    private Position cameraPosition = new Position(DistanceUnit.INCH,
            -0.7165, 7.294, 11.516, 0);

    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
            0, -65, 0, 0);


    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final Robot robot = Robot.getInstance();


    private AprilTag() {
        initAprilTag();
    }

    @Override
    public void periodic() {
        if (alwaysTrue) {
            return;
        }
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        isTracking = false;
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata == null) continue;
            int tagID = detection.id;
            if (tagID == 21) {
                MConstants.PATTERN = MConstants.MotifPattern.GPP;
                continue;
            } else if (tagID == 22) {
                MConstants.PATTERN = MConstants.MotifPattern.PGP;
                continue;
            } else if (tagID == 23) {
                MConstants.PATTERN = MConstants.MotifPattern.PPG;
                continue;
            }
//            aprilPose = new Pose(detection.robotPose.getPosition().x, detection.robotPose.getPosition().y, detection.robotPose.getOrientation().getYaw());
//            rawPose = detection.robotPose;
//            pedroPose = new Pose(detection.ftcPose.)

            isTracking = true;
            aprilPose = new Pose(detection.robotPose.getPosition().toUnit(DistanceUnit.INCH).y + 70.75,
                    -(detection.robotPose.getPosition().toUnit(DistanceUnit.INCH).x) + 70.75,
                    detection.robotPose.getOrientation().getYaw(AngleUnit.RADIANS));



        }
    }

    boolean alwaysTrue = true;
    private void initAprilTag() {
        if (alwaysTrue) {
            return;
        }
        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()

                // The following default settings are available to un-comment and edit as needed.
                //.setDrawAxes(false)
                //.setDrawCubeProjection(false)
                //.setDrawTagOutline(true)
                //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                //.setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                //.setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setCameraPose(cameraPosition, cameraOrientation)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                //.setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                // ... these parameters are fx, fy, cx, cy.
                .setLensIntrinsics(910.448, 910.448, 631.951, 391.95)
                .build();

        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        // eg: Some typical detection data using a Logitech C920 WebCam
        // Decimation = 1 ..  Detect 2" Tag from 10 feet away at 10 Frames per second
        // Decimation = 2 ..  Detect 2" Tag from 6  feet away at 22 Frames per second
        // Decimation = 3 ..  Detect 2" Tag from 4  feet away at 30 Frames Per Second (default)
        // Decimation = 3 ..  Detect 5" Tag from 10 feet away at 30 Frames Per Second (default)
        // Note: Decimation can be changed on-the-fly to adapt during a match.
        //aprilTag.setDecimation(3);

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
        if (USE_WEBCAM) {
            builder.setCamera(robot.camera);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        builder.setCameraResolution(new Size(1280, 800));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        //builder.enableLiveView(true);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        //builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        //visionPortal.setProcessorEnabled(aprilTag, true);

    }
}
