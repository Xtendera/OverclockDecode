package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "Position Based Turret", group = "Competition")
public class tagtest extends LinearOpMode {

    // Hardware
    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Camera settings
    private static final double CAMERA_WIDTH = 640.0;     // Updated for new resolution
    private static final double CAMERA_CENTER_X = CAMERA_WIDTH / 2.0;  // 320

    // Servo settings
    private static final double SERVO_MIN = 0.0;
    private static final double SERVO_MAX = 1.0;
    private static final double SERVO_CENTER = 0.5;
    private static final double POSITION_STEP = 0.005;  // Increased for faster tracking

    // Tracking settings
    private static final double LEFT_BOUNDARY = 290.0;    // Adjusted for 640px width (320 - 30)
    private static final double RIGHT_BOUNDARY = 350.0;   // Adjusted for 640px width (320 + 30)
    private static final double CENTER_ZONE = 60.0;       // Smaller center zone for faster response

    // State variables
    private double currentPosition = SERVO_CENTER;
    private int targetTagID = -1;
    private boolean trackingEnabled = false;

    @Override
    public void runOpMode() {
        initHardware();
        initCamera();

        telemetry.addData("Status", "Ready");
        telemetry.addData("Controls", "A: Select tag | B: Toggle tracking | Y: Center");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            handleControls();

            if (trackingEnabled && targetTagID != -1) {
                trackTarget();
            }

            displayTelemetry();
            sleep(20);  // Faster loop - 50Hz instead of 20Hz
        }

        visionPortal.close();
    }

    private void initHardware() {
        turretServo = hardwareMap.get(Servo.class, "turret_servo");
        turretServo.setPosition(SERVO_CENTER);
        currentPosition = SERVO_CENTER;
    }

    private void initCamera() {
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .build();

        // decimation must be set on the processor instance, not the builder
        aprilTag.setDecimation(2.0f);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))  // Lower resolution for higher FPS
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)  // MJPEG format for better FPS
                .addProcessor(aprilTag)
                .build();
    }

    private void handleControls() {
        // A: Select target tag
        if (gamepad1.a) {
            List<AprilTagDetection> detections = aprilTag.getDetections();
            if (!detections.isEmpty()) {
                targetTagID = detections.get(0).id;
            }
        }

        // B: Toggle tracking
        if (gamepad1.b) {
            trackingEnabled = !trackingEnabled;
        }

        // X: Clear target
        if (gamepad1.x) {
            targetTagID = -1;
            trackingEnabled = false;
        }

        // Y: Center turret
        if (gamepad1.y) {
            currentPosition = SERVO_CENTER;
            turretServo.setPosition(currentPosition);
        }

        // Manual control with sticks (when not tracking)
        if (!trackingEnabled) {
            if (Math.abs(gamepad1.left_stick_x) > 0.1) {
                currentPosition += gamepad1.left_stick_x * 0.01;
                currentPosition = Range.clip(currentPosition, SERVO_MIN, SERVO_MAX);
                turretServo.setPosition(currentPosition);
            }
        }
    }

    private void trackTarget() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagDetection targetTag = null;

        // Find our target
        for (AprilTagDetection detection : detections) {
            if (detection.id == targetTagID) {
                targetTag = detection;
                break;
            }
        }

        if (targetTag != null) {
            double tagCenterX = targetTag.center.x;

            if (tagCenterX < LEFT_BOUNDARY) {
                // Tag is left - move servo left
                currentPosition -= POSITION_STEP;
                currentPosition = Math.max(currentPosition, SERVO_MIN);
                turretServo.setPosition(currentPosition);

            } else if (tagCenterX > RIGHT_BOUNDARY) {
                // Tag is right - move servo right
                currentPosition += POSITION_STEP;
                currentPosition = Math.min(currentPosition, SERVO_MAX);
                turretServo.setPosition(currentPosition);
            }
            // If tag is between boundaries, don't move
        }
        // If target not found, hold position
    }

    private void displayTelemetry() {
        telemetry.addData("Servo Position", "%.4f", currentPosition);
        telemetry.addData("Target Tag", targetTagID == -1 ? "None" : targetTagID);
        telemetry.addData("Tracking", trackingEnabled ? "ON" : "OFF");

        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Tags Detected", detections.size());

        if (trackingEnabled && targetTagID != -1) {
            AprilTagDetection target = null;
            for (AprilTagDetection detection : detections) {
                if (detection.id == targetTagID) {
                    target = detection;
                    break;
                }
            }

            if (target != null) {
                double tagX = target.center.x;
                telemetry.addData("Target X", "%.0f", tagX);

                if (tagX < LEFT_BOUNDARY) {
                    telemetry.addData("Status", "ADJUSTING LEFT");
                } else if (tagX > RIGHT_BOUNDARY) {
                    telemetry.addData("Status", "ADJUSTING RIGHT");
                } else {
                    telemetry.addData("Status", "LOCKED IN CENTER");
                }

                telemetry.addData("Boundaries", "Left: %.0f | Right: %.0f", LEFT_BOUNDARY, RIGHT_BOUNDARY);
            } else {
                telemetry.addData("Status", "TARGET LOST - HOLDING POSITION");
            }
        }

        if (!detections.isEmpty()) {
            telemetry.addLine("Available Tags:");
            for (AprilTagDetection detection : detections) {
                telemetry.addData("  Tag " + detection.id, "X: %.0f", detection.center.x);
            }
        }

        telemetry.update();
    }
}
