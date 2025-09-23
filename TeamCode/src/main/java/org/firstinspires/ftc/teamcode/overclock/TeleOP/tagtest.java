package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "AprilTag Turret Tracker")
public class tagtest extends LinearOpMode {

    // Hardware
    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Servo configuration for goBilda 5-turn servo
    private static final double SERVO_MIN_POSITION = 0.0;    // 0 degrees
    private static final double SERVO_MAX_POSITION = 1.0;    // 1800 degrees (5 full turns)
    private static final double SERVO_CENTER_POSITION = 0.5; // 900 degrees (2.5 turns)
    private static final double DEGREES_PER_SERVO_UNIT = 1800.0; // 5 turns * 360 degrees

    // Tracking parameters
    private static final double CAMERA_WIDTH_PIXELS = 640.0;
    private static final double CAMERA_FOV_DEGREES = 60.0; // Adjust based on your camera
    private static final double TRACKING_DEADBAND = 20.0; // Pixels - don't move if target is within this range
    private static final double MAX_SERVO_SPEED = 0.02; // Maximum servo position change per loop
    private static final double TRACKING_GAIN = 0.001; // Proportional gain for tracking

    // Reset management
    private static final double RESET_THRESHOLD_DEGREES = 720.0; // Reset after 2 full turns
    private static final double RESET_SPEED = 0.05; // Speed during reset operation

    // State variables
    private double currentServoPosition = SERVO_CENTER_POSITION;
    private double targetAngleOffset = 0.0;
    private boolean isResetting = false;
    private boolean hasValidTarget = false;
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime lastDetectionTime = new ElapsedTime();

    // Target tracking
    private int targetAprilTagId = -1; // -1 means track any tag

    @Override
    public void runOpMode() {
        // Initialize hardware
        initializeHardware();
        initializeAprilTag();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Instructions", "Press A to set target tag, B to track any tag");
        telemetry.update();

        waitForStart();
        runtime.reset();
        lastDetectionTime.reset();

        while (opModeIsActive()) {
            // Handle gamepad input for target selection
            handleGamepadInput();

            // Update turret tracking
            updateTurretTracking();

            // Display telemetry
            updateTelemetry();

            sleep(20); // 50Hz update rate
        }

        visionPortal.close();
    }

    private void initializeHardware() {
        // Initialize the turret servo
        turretServo = hardwareMap.get(Servo.class, "turret_servo");
        turretServo.setPosition(SERVO_CENTER_POSITION);
        currentServoPosition = SERVO_CENTER_POSITION;
    }

    private void initializeAprilTag() {
        // Create the AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .build();

        // Create the vision portal
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    private void handleGamepadInput() {
        // Press A to set target to currently visible tag
        if (gamepad1.a && !isResetting) {
            List<AprilTagDetection> detections = aprilTag.getDetections();
            if (!detections.isEmpty()) {
                targetAprilTagId = detections.get(0).id;
                telemetry.addData("Target Set", "ID: " + targetAprilTagId);
            }
        }

        // Press B to track any visible tag
        if (gamepad1.b) {
            targetAprilTagId = -1;
            telemetry.addData("Target Set", "Any AprilTag");
        }

        // Press X to manually reset turret
        if (gamepad1.x && !isResetting) {
            initiateReset();
        }
    }

    private void updateTurretTracking() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagDetection targetDetection = findTargetDetection(detections);

        if (targetDetection != null) {
            hasValidTarget = true;
            lastDetectionTime.reset();

            if (!isResetting) {
                // Calculate tracking adjustment
                double pixelError = targetDetection.center.x - (CAMERA_WIDTH_PIXELS / 2.0);

                // Only move if outside deadband
                if (Math.abs(pixelError) > TRACKING_DEADBAND) {
                    // Convert pixel error to angle offset
                    double angleError = (pixelError / CAMERA_WIDTH_PIXELS) * CAMERA_FOV_DEGREES;

                    // Calculate desired servo movement
                    double servoAdjustment = angleError * TRACKING_GAIN;

                    // Limit servo speed
                    servoAdjustment = Math.max(-MAX_SERVO_SPEED, Math.min(MAX_SERVO_SPEED, servoAdjustment));

                    // Update servo position
                    double newPosition = currentServoPosition + servoAdjustment;

                    // Check if we need to reset
                    double currentAngle = (currentServoPosition - SERVO_CENTER_POSITION) * DEGREES_PER_SERVO_UNIT;
                    if (Math.abs(currentAngle) > RESET_THRESHOLD_DEGREES) {
                        initiateReset();
                    } else {
                        // Apply the movement
                        newPosition = Math.max(SERVO_MIN_POSITION, Math.min(SERVO_MAX_POSITION, newPosition));
                        turretServo.setPosition(newPosition);
                        currentServoPosition = newPosition;
                    }
                }
            }
        } else {
            hasValidTarget = false;

            // If we haven't seen a target for a while and we're far from center, reset
            if (lastDetectionTime.seconds() > 2.0 && !isResetting) {
                double currentAngle = Math.abs((currentServoPosition - SERVO_CENTER_POSITION) * DEGREES_PER_SERVO_UNIT);
                if (currentAngle > 90.0) { // If more than 90 degrees from center
                    initiateReset();
                }
            }
        }

        // Handle reset operation
        if (isResetting) {
            performReset();
        }
    }

    private AprilTagDetection findTargetDetection(List<AprilTagDetection> detections) {
        if (detections.isEmpty()) {
            return null;
        }

        // If tracking a specific tag
        if (targetAprilTagId != -1) {
            for (AprilTagDetection detection : detections) {
                if (detection.id == targetAprilTagId) {
                    return detection;
                }
            }
            return null; // Specific tag not found
        }

        // If tracking any tag, return the closest one to center
        AprilTagDetection bestDetection = null;
        double smallestError = Double.MAX_VALUE;

        for (AprilTagDetection detection : detections) {
            double centerError = Math.abs(detection.center.x - (CAMERA_WIDTH_PIXELS / 2.0));
            if (centerError < smallestError) {
                smallestError = centerError;
                bestDetection = detection;
            }
        }

        return bestDetection;
    }

    private void initiateReset() {
        isResetting = true;
        telemetry.addData("Status", "Resetting turret to center...");
    }

    private void performReset() {
        double errorToCenter = SERVO_CENTER_POSITION - currentServoPosition;

        if (Math.abs(errorToCenter) < 0.01) {
            // Reset complete
            isResetting = false;
            currentServoPosition = SERVO_CENTER_POSITION;
            turretServo.setPosition(SERVO_CENTER_POSITION);
        } else {
            // Move towards center
            double resetStep = Math.signum(errorToCenter) * RESET_SPEED;
            if (Math.abs(resetStep) > Math.abs(errorToCenter)) {
                resetStep = errorToCenter;
            }

            currentServoPosition += resetStep;
            turretServo.setPosition(currentServoPosition);
        }
    }

    private void updateTelemetry() {
        // Current servo status
        double currentAngle = (currentServoPosition - SERVO_CENTER_POSITION) * DEGREES_PER_SERVO_UNIT;
        telemetry.addData("Servo Position", "%.3f (%.1f°)", currentServoPosition, currentAngle);

        // Tracking status
        telemetry.addData("Target Tag ID", targetAprilTagId == -1 ? "Any" : targetAprilTagId);
        telemetry.addData("Has Target", hasValidTarget);
        telemetry.addData("Is Resetting", isResetting);

        // Detection info
        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Tags Detected", detections.size());

        AprilTagDetection target = findTargetDetection(detections);
        if (target != null) {
            double pixelError = target.center.x - (CAMERA_WIDTH_PIXELS / 2.0);
            telemetry.addData("Target Center", "%.0f px (Error: %.0f)", target.center.x, pixelError);
            telemetry.addData("Target ID", target.id);
        }

        // Runtime
        telemetry.addData("Runtime", "%.1f seconds", runtime.seconds());

        // Instructions
        telemetry.addLine();
        telemetry.addData("Controls", "A: Set target | B: Track any | X: Reset");

        telemetry.update();
    }
}