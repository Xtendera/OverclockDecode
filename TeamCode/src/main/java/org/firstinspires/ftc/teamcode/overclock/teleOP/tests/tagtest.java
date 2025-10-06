package org.firstinspires.ftc.teamcode.overclock.teleOP.tests;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "AprilTag Turret Tracker v6", group = "Competition")
public class tagtest extends OpMode {

    // Hardware
    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Camera settings - OV9281 Arducam optimized
    private static final int CAMERA_WIDTH = 1280;
    private static final int CAMERA_HEIGHT = 800;
    private static final int CAMERA_CENTER_X = CAMERA_WIDTH / 2;  // 640
    private static final int CAMERA_CENTER_Y = CAMERA_HEIGHT / 2; // 400

    // Servo settings
    private static final double SERVO_MIN = 0.0;
    private static final double SERVO_MAX = 1.0;
    private static final double SERVO_CENTER = 0.5;
    private static final double POSITION_STEP = 0.006;  // Fast step for edge tracking
    private static final double SLOW_STEP = 0.002;      // Slow step for center tracking

    // Edge detection boundaries
    private static final double LEFT_EDGE_THRESHOLD = 100.0;    // If tag X < 100, it's leaving left
    private static final double RIGHT_EDGE_THRESHOLD = 1180.0;  // If tag X > 1180, it's leaving right
    private static final double CENTER_ZONE_LEFT = 540.0;       // Center zone boundaries
    private static final double CENTER_ZONE_RIGHT = 740.0;

    // Alignment settings - adjustable like your original code
    private int centerThreshold = 50; // Default: 50 pixels from center for "aligned" status
    private static final int MIN_THRESHOLD = 10;   // Minimum threshold
    private static final int MAX_THRESHOLD = 200;  // Maximum threshold
    private static final int THRESHOLD_STEP = 10;  // Adjustment step size

    // State variables
    private double currentPosition = SERVO_CENTER;
    private int targetTagID = 12;  // Automatically target tag 12
    private boolean trackingEnabled = true;  // Start with tracking enabled

    // Edge detection state variables
    private double lastKnownTagX = CAMERA_CENTER_X;
    private boolean tagWasVisible = false;
    private int currentTagStatus = 0; // Use int instead of enum for now
    private ElapsedTime lastSeenTimer = new ElapsedTime();

    // Timing controls
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime detectionTimer = new ElapsedTime();
    private static final double DETECTION_INTERVAL_MS = 30; // Fast detection for edge tracking

    // Detection results
    private AlignmentResult currentAlignment = new AlignmentResult();

    // Gamepad control state management
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing AprilTag Turret Tracker v6...");
        telemetry.update();

        initHardware();
        initAprilTag();
        waitForCameraReady();

        telemetry.addData("Status", "Ready! Press START to begin");
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        detectionTimer.reset();
        lastSeenTimer.reset();
    }

    @Override
    public void loop() {
        handleControls();

        // Get current AprilTag detections
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // Process detections at controlled intervals
        if (detectionTimer.milliseconds() > DETECTION_INTERVAL_MS) {
            processDetections(currentDetections);

            // Auto-track tag 12 with edge detection
            if (trackingEnabled) {
                autoTrackTarget();
            }

            detectionTimer.reset();
        }

        displayTelemetry(currentDetections);
    }

    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    private void initHardware() {
        turretServo = hardwareMap.get(Servo.class, "turret_servo");
        turretServo.setPosition(SERVO_CENTER);
        currentPosition = SERVO_CENTER;
    }

    private void initAprilTag() {
        // Use your optimized AprilTag settings
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        // Use your optimized camera settings
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 800))
                .enableLiveView(true)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setAutoStopLiveView(false)
                .addProcessor(aprilTag)
                .build();
    }

    private void waitForCameraReady() {
        ElapsedTime initTimer = new ElapsedTime();
        initTimer.reset();

        while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING && initTimer.seconds() < 10) {
            telemetry.addData("Status", "Waiting for camera...");
            telemetry.addData("Camera State", visionPortal.getCameraState());
            telemetry.update();
        }
    }

    private void handleControls() {
        // Threshold adjustment (from your original code)
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;

        if (currentDpadUp && !lastDpadUp) {
            centerThreshold = Math.min(MAX_THRESHOLD, centerThreshold + THRESHOLD_STEP);
        }

        if (currentDpadDown && !lastDpadDown) {
            centerThreshold = Math.max(MIN_THRESHOLD, centerThreshold - THRESHOLD_STEP);
        }

        lastDpadUp = currentDpadUp;
        lastDpadDown = currentDpadDown;

        // Turret controls
        boolean currentA = gamepad1.a;
        boolean currentB = gamepad1.b;
        boolean currentX = gamepad1.x;
        boolean currentY = gamepad1.y;

        // A: Select target tag
        if (currentA && !lastA) {
            if (currentAlignment.status != AlignmentStatus.NO_TAG) {
                targetTagID = currentAlignment.tagId;
            }
        }

        // B: Toggle tracking
        if (currentB && !lastB) {
            trackingEnabled = !trackingEnabled;
        }

        // X: Clear target
        if (currentX && !lastX) {
            targetTagID = -1;
            trackingEnabled = false;
        }

        // Y: Center turret
        if (currentY && !lastY) {
            currentPosition = SERVO_CENTER;
            turretServo.setPosition(currentPosition);
        }

        lastA = currentA;
        lastB = currentB;
        lastX = currentX;
        lastY = currentY;

        // Manual control with sticks (when not tracking)
        if (!trackingEnabled && Math.abs(gamepad1.left_stick_x) > 0.1) {
            currentPosition += gamepad1.left_stick_x * 0.008;
            currentPosition = Range.clip(currentPosition, SERVO_MIN, SERVO_MAX);
            turretServo.setPosition(currentPosition);
        }
    }

    private void processDetections(List<AprilTagDetection> detections) {
        // Reset alignment result
        currentAlignment = new AlignmentResult();
        currentAlignment.tagsDetected = detections.size();
        currentAlignment.timestamp = runtime.seconds();

        if (detections.size() == 0) {
            currentAlignment.status = AlignmentStatus.NO_TAG;
            return;
        }


        // Find target tag or use first detection
        AprilTagDetection detection = null;
        if (targetTagID != -1) {
            // Look for specific target
            for (AprilTagDetection det : detections) {
                if (det.id == targetTagID) {
                    detection = det;
                    break;
                }
            }
        }

        if (detection == null) {
            detection = detections.get(0); // Use first detected tag
        }

        // Extract detection data (using your logic)
        double tagCenterX = detection.center.x;
        double tagCenterY = detection.center.y;
        double horizontalDiff = tagCenterX - CAMERA_CENTER_X;

        // Store detection information
        currentAlignment.tagId = detection.id;
        currentAlignment.tagCenterX = tagCenterX;
        currentAlignment.tagCenterY = tagCenterY;
        currentAlignment.horizontalDiff = horizontalDiff;
        currentAlignment.verticalDiff = tagCenterY - CAMERA_CENTER_Y;

        // Safely get pose data - check for null first
        if (detection.ftcPose != null) {
            currentAlignment.distance = detection.ftcPose.range;
            currentAlignment.bearing = detection.ftcPose.bearing;
            currentAlignment.elevation = detection.ftcPose.elevation;
        } else {
            // Set default values when pose data is not available
            currentAlignment.distance = 0.0;
            currentAlignment.bearing = 0.0;
            currentAlignment.elevation = 0.0;
        }

        // Determine alignment status based on current threshold
        if (Math.abs(horizontalDiff) <= centerThreshold) {
            currentAlignment.status = AlignmentStatus.CENTERED;
        } else if (horizontalDiff > 0) {
            currentAlignment.status = AlignmentStatus.TAG_TO_RIGHT;
        } else {
            currentAlignment.status = AlignmentStatus.TAG_TO_LEFT;
        }




        // Calculate alignment quality percentage
        currentAlignment.alignmentQuality = Math.max(0,
                (1.0 - Math.abs(horizontalDiff) / (CAMERA_WIDTH / 2.0)) * 100);
    }

    private void autoTrackTarget() {
        if (currentAlignment.status == AlignmentStatus.NO_TAG ||
                currentAlignment.tagId != targetTagID) {
            return; // Target not found, hold position
        }

        // Use your alignment logic for turret movement
        if (currentAlignment.status == AlignmentStatus.TAG_TO_LEFT) {
            // Tag is left - move servo left (decrease position)
            currentPosition -= POSITION_STEP;
            currentPosition = Math.max(currentPosition, SERVO_MIN);
            turretServo.setPosition(currentPosition);

        } else if (currentAlignment.status == AlignmentStatus.TAG_TO_RIGHT) {
            // Tag is right - move servo right (increase position)
            currentPosition += POSITION_STEP;
            currentPosition = Math.min(currentPosition, SERVO_MAX);
            turretServo.setPosition(currentPosition);
        }
        // If CENTERED, don't move (stay locked)
    }

    private void displayTelemetry(List<AprilTagDetection> detections) {
        // Header
        telemetry.addData("AprilTag Turret v6", "Runtime: %.1f sec", runtime.seconds());
        telemetry.addData("═══════════════════════", "");

        // Servo status
        telemetry.addData("Servo Position", "%.4f", currentPosition);
        telemetry.addData("Target Tag ID", targetTagID);
        telemetry.addData("Tracking Status", currentTagStatus);
        telemetry.addLine();

        // Edge detection boundaries
        telemetry.addData("Left Edge Threshold", "< " + LEFT_EDGE_THRESHOLD + " px");
        telemetry.addData("Center Zone", CENTER_ZONE_LEFT + " to " + CENTER_ZONE_RIGHT + " px");
        telemetry.addData("Right Edge Threshold", "> " + RIGHT_EDGE_THRESHOLD + " px");
        telemetry.addLine();

        // Detection info
        telemetry.addData("Tags Detected", detections.size());
        telemetry.addData("Alignment Threshold", "±" + centerThreshold + " pixels");

        // Show all available tags
        if (!detections.isEmpty()) {
            StringBuilder tagIds = new StringBuilder();
            for (AprilTagDetection detection : detections) {
                tagIds.append(detection.id).append(" ");
            }
            telemetry.addData("Available Tags", tagIds.toString());
        }

        telemetry.addLine();

        // Alignment status (using your detailed display logic)
        if (currentAlignment.status == AlignmentStatus.NO_TAG) {
            telemetry.addData("Status", "🔍 NO TAGS");
        } else {
            telemetry.addData("Current Tag", currentAlignment.tagId);
            telemetry.addData("Tag Position", "X: %.0f, Y: %.0f",
                    currentAlignment.tagCenterX, currentAlignment.tagCenterY);

            // Only show distance if pose data is available
            if (currentAlignment.distance > 0) {
                telemetry.addData("Distance", "%.1f inches", currentAlignment.distance);
            } else {
                telemetry.addData("Distance", "No pose data");
            }

            telemetry.addData("Horizontal Error", "%.1f pixels", currentAlignment.horizontalDiff);
            telemetry.addData("Alignment Quality", "%.1f%%", currentAlignment.alignmentQuality);

            // Status display
            switch (currentAlignment.status) {
                case CENTERED:
                    telemetry.addData("Status", "✅ CENTERED & LOCKED");
                    break;
                case TAG_TO_LEFT:
                    telemetry.addData("Status", "⬅️ TRACKING LEFT");
                    break;
                case TAG_TO_RIGHT:
                    telemetry.addData("Status", "➡️ TRACKING RIGHT");
                    break;
            }

        }
        telemetry.addLine();

        // Controls
        telemetry.addData("Controls", "A: Select | B: Track | X: Clear | Y: Center");
        telemetry.addData("Threshold", "Dpad Up/Down (±" + THRESHOLD_STEP + ")");
        telemetry.addData("Manual", "Left stick (when not tracking)");

        telemetry.update();
    }

    // Status enumeration for edge detection
    public enum TagStatus {
        SEARCHING,          // Initial state, looking for tag
        CENTERED,           // Tag in center zone - locked
        TRACKING_LEFT,      // Tag left of center - gentle correction
        TRACKING_RIGHT,     // Tag right of center - gentle correction
        LEAVING_LEFT,       // Tag near/past left edge - aggressive left
        LEAVING_RIGHT,      // Tag near/past right edge - aggressive right
        SEARCHING_LEFT,     // Tag lost, continuing left search
        SEARCHING_RIGHT,    // Tag lost, continuing right search
        LOST_HOLD          // Tag lost for too long - hold position
    }

    // Your alignment classes
    public enum AlignmentStatus {
        NO_TAG, CENTERED, TAG_TO_LEFT, TAG_TO_RIGHT
    }

    public static class AlignmentResult {
        public AlignmentStatus status = AlignmentStatus.NO_TAG;
        public int tagsDetected = 0;
        public double timestamp = 0;
        public int tagId = -1;
        public double tagCenterX = 0;
        public double tagCenterY = 0;
        public double horizontalDiff = 0;
        public double verticalDiff = 0;
        public double alignmentQuality = 0;
        public double distance = 0;
        public double bearing = 0;
        public double elevation = 0;
    }
}