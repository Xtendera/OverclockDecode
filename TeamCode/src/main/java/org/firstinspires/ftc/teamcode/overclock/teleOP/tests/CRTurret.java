package org.firstinspires.ftc.teamcode.overclock.teleOP.tests;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

//@TeleOp(name = "Not CRTurret")
public class CRTurret extends LinearOpMode {
    private long lastCycle = System.currentTimeMillis();
    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;


    private static final int CAMERA_WIDTH = 1280;
    private static final int CAMERA_HEIGHT = 800;



    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    /**
     * The variable to store our instance of the AprilTag processor.
     */

    @Override
    public void runOpMode() {

        initAprilTag();
        turretServo = hardwareMap.servo.get("turret_servo");
        turretServo.setPosition(0);



        // Wait for the DS start button to be touched.
        telemetry.addData("DS preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            while (opModeIsActive()) {
                List<AprilTagDetection> currentDetections = aprilTag.getDetections();

                telemetryAprilTag();
                turretServo.setPosition(0);
                if (!currentDetections.isEmpty()) {
                    long varvar = System.currentTimeMillis();
                    telemetry.addData("Cycle Time: ", varvar - lastCycle);
                    lastCycle = varvar;
                    for (AprilTagDetection detection:
                         currentDetections) {
                        if (detection.id != 20) { // Red is 24
//                            break;
                            continue;
                        }
                        // Calculate how far the detection is from center (normalized)
                        double TurretPower = Math.abs(detection.center.x - ((double) CAMERA_WIDTH / 2)) / 600;

                        // Get current servo position
                        double currentPosition = turretServo.getPosition();

                        // Calculate movement amount (scaled for 0-0.71 range)
                        double movement = (Math.pow(TurretPower, 2.0)) * 0.8 * 0.71; // Scale by max rotation

                        // Apply deadzone of 60 pixels from center
                        if (detection.center.x > (double) CAMERA_WIDTH / 2 && Math.abs(detection.center.x - ((double) CAMERA_WIDTH / 2)) > 60) {
                            // Target is to the right, move servo positively
                            double newPosition = Math.min(currentPosition + movement, 0.71);
                            turretServo.setPosition(newPosition);
                        } else if (Math.abs(detection.center.x - ((double) CAMERA_WIDTH / 2)) > 60) {
                            // Target is to the left, move servo negatively
                            double newPosition = Math.max(currentPosition - movement, 0.0);
                            turretServo.setPosition(newPosition);
                        }



//                        double currentPos = turretServo.getPosition();
//                        double centerX = (double) CAMERA_WIDTH / 2;
//                        double error = ion.center.x - centerX;

                        // Only move if outside deadzone
//                        if (Math.abs(error) >= 55f) {
//                            double adjustment = error * 0.0001; // Much smaller gain
//                            double newPos = currentPos - adjustment; // Negative because servo direction
//
//                            newPos = Math.max(-1.0, Math.min(1.0, newPos));
//                            turretServo.setPosition(newPos);
//                        }
//                        telemetry.addData("Error", error);
//                        telemetry.addData("Servo Pos", turretServo.getPosition());
                        telemetry.update();
                    }

                }

                // Push telemetry to the Driver Station.



                // Save CPU resources; can resume streaming when needed.
                if (gamepad1.dpad_down) {
                    visionPortal.stopStreaming();
                } else if (gamepad1.dpad_up) {
                    visionPortal.resumeStreaming();
                }

                // Share the CPU.
                sleep(20);
            }
        }

        // Save more CPU resources when camera is no longer needed.
        visionPortal.close();

    }   // end method runOpMode()

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag() {

        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()

                // The following default settings are available to un-comment and edit as needed.
                //.setDrawAxes(false)
                //.setDrawCubeProjection(false)
                //.setDrawTagOutline(true)
                //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                //.setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                //.setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                //.setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                // ... these parameters are fx, fy, cx, cy.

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
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        builder.setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        builder.enableLiveView(false);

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

    }   // end method initAprilTag()


    /**
     * Add telemetry about AprilTag detections.
     */
    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            } else {
                telemetry.addLine(String.format("\n==== (ID %d) Unknown", detection.id));
                telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detection.center.x, detection.center.y));
            }
//            telemetry.addLine("Pos: " + turretServo.getPosition());



        }   // end for() loop

        // Add "key" information to telemetry
        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }   // end method telemetryAprilTag()
}
