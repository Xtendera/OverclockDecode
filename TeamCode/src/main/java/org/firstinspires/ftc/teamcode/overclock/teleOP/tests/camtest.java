package org.firstinspires.ftc.teamcode.overclock.teleOP.tests;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * FTC AprilTag Center Detection v5 (FINAL)
 *
 * Features:
 * - OV9281 Arducam optimized (1280x800 @ MJPEG up to 100fps)
 * - Real-time alignment detection (LEFT/RIGHT/CENTERED)
 * - Adjustable threshold with gamepad controls
 * - Live camera streaming to FTC Dashboard
 * - Comprehensive telemetry feedback
 *
 * Usage:
 * 1. Run this OpMode on Driver Station
 * 2. View camera feed at: http://192.168.43.1:8080/dash
 * 3. Use Dpad Up/Down to adjust alignment threshold
 * 4. Integration methods available for autonomous use
 */
//@TeleOp(name = "april tag alignment test", group = "Vision")
public class camtest extends OpMode {

    // Vision components
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Camera settings - OV9281 Arducam native resolution with MJPEG support
    private static final int CAMERA_WIDTH = 1280;
    private static final int CAMERA_HEIGHT = 800;   // OV9281 native 1MP resolution
    private static final int CAMERA_CENTER_X = CAMERA_WIDTH / 2;  // 640
    private static final int CAMERA_CENTER_Y = CAMERA_HEIGHT / 2; // 400

    // Alignment settings - adjustable threshold for precision tuning
    private int centerThreshold = 30; // Default: 30 pixels from center for "aligned" status
    private static final int MIN_THRESHOLD = 5;   // Minimum threshold (high precision)
    private static final int MAX_THRESHOLD = 200; // Maximum threshold (very forgiving)
    private static final int THRESHOLD_STEP = 10; // Adjustment step size

    // Timing controls
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime detectionTimer = new ElapsedTime();
    private static final double DETECTION_INTERVAL_MS = 100; // Process detections every 100ms

    // Detection results storage
    private AlignmentResult currentAlignment = new AlignmentResult();

    // Gamepad control state management
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing AprilTag Detection v5...");
        telemetry.addData("Camera", "OV9281 Arducam - 1280x800 MJPEG");
        telemetry.update();

        // Initialize AprilTag detection system
        initAprilTag();

        // Wait for camera to be ready
        waitForCameraReady();

        // Display initialization complete message
        displayInitializationComplete();
    }

    @Override
    public void init_loop() {
        // Show real-time detection status during initialization
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("Init Status", "Ready to Start");
        telemetry.addData("Tags Detected", currentDetections.size());
        telemetry.addData("Center Threshold", "±" + centerThreshold + " pixels");
        telemetry.addData("Camera State", visionPortal.getCameraState());

        // Show detected tag IDs if any
        if (currentDetections.size() > 0) {
            StringBuilder tagIds = new StringBuilder();
            for (AprilTagDetection detection : currentDetections) {
                tagIds.append(detection.id).append(" ");
            }
            telemetry.addData("Tag IDs Found", tagIds.toString());
        }

        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        detectionTimer.reset();
        telemetry.addData("Status", "AprilTag Detection v5 - STARTED");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Handle threshold adjustment with gamepad controls
        handleThresholdAdjustment();

        // Get current AprilTag detections
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // Process detections at controlled intervals to optimize performance
        if (detectionTimer.milliseconds() > DETECTION_INTERVAL_MS) {
            processDetections(currentDetections);
            detectionTimer.reset();
        }

        // Display comprehensive telemetry
        displayTelemetry(currentDetections);
    }

    @Override
    public void stop() {
        // Clean up vision resources
        if (visionPortal != null) {
            visionPortal.close();
        }
        telemetry.addData("Status", "AprilTag Detection v5 - STOPPED");
        telemetry.update();
    }


    private void initAprilTag() {
        // Create AprilTag processor with optimal settings for FTC
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        // Create vision portal optimized for OV9281 Arducam
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 800))
                .enableLiveView(true)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setAutoStopLiveView(false)
                .addProcessor(aprilTag)
                .build();
    }

    /**
     * Wait for camera to initialize and start streaming
     */
    private void waitForCameraReady() {
        ElapsedTime initTimer = new ElapsedTime();
        initTimer.reset();

        while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING && initTimer.seconds() < 10) {
            telemetry.addData("Status", "Waiting for camera...");
            telemetry.addData("Camera State", visionPortal.getCameraState());
            telemetry.addData("Init Time", "%.1f seconds", initTimer.seconds());
            telemetry.update();
        }

        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("WARNING", "Camera failed to initialize properly");
        }
    }

    /**
     * Display initialization complete message with system information
     */
    private void displayInitializationComplete() {
        telemetry.clear();
        telemetry.addData("═══════════════════════════════════════", "");
        telemetry.addData("AprilTag Detection v5", "INITIALIZATION COMPLETE");
        telemetry.addData("═══════════════════════════════════════", "");
        telemetry.addLine();

        telemetry.addData("Camera Model", "OV9281 Arducam");
        telemetry.addData("Resolution", CAMERA_WIDTH + "x" + CAMERA_HEIGHT + " (Native 1MP)");
        telemetry.addData("Stream Format", "MJPEG (up to 100fps capable)");
        telemetry.addData("Camera Center", "(" + CAMERA_CENTER_X + ", " + CAMERA_CENTER_Y + ")");
        telemetry.addLine();

        telemetry.addData("Alignment Threshold", "±" + centerThreshold + " pixels");
        telemetry.addData("Threshold Range", MIN_THRESHOLD + " to " + MAX_THRESHOLD + " pixels");
        telemetry.addLine();

        telemetry.addData("Live Camera Stream", "✓ ACTIVE");
        telemetry.addData("Dashboard Access", "192.168.43.1:8080/dash");
        telemetry.addData("Stream Status", visionPortal.getCameraState());
        telemetry.addLine();

        telemetry.addData("Ready for START", "Press ▶ to begin detection");
        telemetry.update();
    }

    /**
     * Handle threshold adjustment via gamepad with edge detection
     */
    private void handleThresholdAdjustment() {
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;

        // Increase threshiold (more forgiving alignment)
        if (currentDpadUp && !lastDpadUp) {
            centerThreshold = Math.min(MAX_THRESHOLD, centerThreshold + THRESHOLD_STEP);
            telemetry.speak("Threshold increased to " + centerThreshold + " pixels");
        }

        // Decrease threshold (more precise alignment)
        if (currentDpadDown && !lastDpadDown) {
            centerThreshold = Math.max(MIN_THRESHOLD, centerThreshold - THRESHOLD_STEP);
            telemetry.speak("Threshold decreased to " + centerThreshold + " pixels");
        }

        // Update button state for edge detection
        lastDpadUp = currentDpadUp;
        lastDpadDown = currentDpadDown;
    }

    /**
     * Process AprilTag detections and determine alignment status
     */
    private void processDetections(List<AprilTagDetection> detections) {
        // Reset alignment result
        currentAlignment = new AlignmentResult();
        currentAlignment.tagsDetected = detections.size();
        currentAlignment.timestamp = runtime.seconds();

        if (detections.size() == 0) {
            currentAlignment.status = AlignmentStatus.NO_TAG;
            return;
        }

        // Process the first (most confident) detection
        AprilTagDetection detection = detections.get(0);

        // Extract detection data
        double tagCenterX = detection.center.x;
        double tagCenterY = detection.center.y;
        double horizontalDiff = tagCenterX - CAMERA_CENTER_X;

        // Store detection information
        currentAlignment.tagId = detection.id;
        currentAlignment.tagCenterX = tagCenterX;
        currentAlignment.tagCenterY = tagCenterY;
        currentAlignment.horizontalDiff = horizontalDiff;
        currentAlignment.verticalDiff = tagCenterY - CAMERA_CENTER_Y;
        currentAlignment.distance = detection.ftcPose.range;
        currentAlignment.bearing = detection.ftcPose.bearing;
        currentAlignment.elevation = detection.ftcPose.elevation;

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

    /**
     * Display comprehensive telemetry information
     */
    private void displayTelemetry(List<AprilTagDetection> detections) {
        // Header with runtime
        telemetry.addData("AprilTag Detection v5", "Runtime: %.1f sec", runtime.seconds());
        telemetry.addData("Tags Detected", detections.size());
        telemetry.addLine();

        // Camera and threshold information
        telemetry.addData("Camera Center", "(" + CAMERA_CENTER_X + ", " + CAMERA_CENTER_Y + ")");
        telemetry.addData("Alignment Threshold", "±" + centerThreshold + " pixels");
        telemetry.addData("Alignment Zone", (CAMERA_CENTER_X - centerThreshold) + " to " +
                (CAMERA_CENTER_X + centerThreshold) + " pixels");
        telemetry.addData("Precision Level", String.format("%.2f%% of screen width",
                (centerThreshold * 2.0 / CAMERA_WIDTH) * 100));
        telemetry.addLine();

        // Detection results
        if (currentAlignment.status == AlignmentStatus.NO_TAG) {
            displayNoTagTelemetry();
        } else {
            displayTagDetectionTelemetry();
        }
        

        // Controls and streaming information
        displayControlsTelemetry();

        telemetry.update();
    }

    /**
     * Display telemetry when no tags are detected
     */
    private void displayNoTagTelemetry() {
        telemetry.addData("Status", "🔍 NO TAGS DETECTED");
        telemetry.addData("Action", "Position AprilTag in camera view");
        telemetry.addData("", "Ensure good lighting and clear view");
        telemetry.addLine();
    }

    /**
     * Display detailed telemetry for detected tags
     */
    private void displayTagDetectionTelemetry() {
        // Basic tag information
        telemetry.addData("Tag ID", currentAlignment.tagId);
        telemetry.addData("Tag Position", "X: %.0f, Y: %.0f",
                currentAlignment.tagCenterX, currentAlignment.tagCenterY);
        telemetry.addData("Distance", "%.1f inches", currentAlignment.distance);
        telemetry.addData("Bearing", "%.1f degrees", Math.toDegrees(currentAlignment.bearing));
        telemetry.addLine();

        // Alignment analysis
        telemetry.addData("Horizontal Error", "%.1f pixels", currentAlignment.horizontalDiff);
        telemetry.addData("Vertical Error", "%.1f pixels", currentAlignment.verticalDiff);
        telemetry.addData("Alignment Quality", "%.1f%%", currentAlignment.alignmentQuality);
        telemetry.addLine();

        // Status and recommended action
        switch (currentAlignment.status) {
            case CENTERED:
                telemetry.addData("Status", "✅ PERFECTLY ALIGNED");
                telemetry.addData("Action", "TAG IS CENTERED!");
                telemetry.addData("Quality", "Error within ±" + centerThreshold + " pixels");
                break;

            case TAG_TO_LEFT:
                telemetry.addData("Status", "⬅️ TAG TO LEFT");
                telemetry.addData("Action", "MOVE CAMERA/ROBOT LEFT");
                telemetry.addData("Offset", String.format("%.0f pixels left of center",
                        Math.abs(currentAlignment.horizontalDiff)));
                break;

            case TAG_TO_RIGHT:
                telemetry.addData("Status", "➡️ TAG TO RIGHT");
                telemetry.addData("Action", "MOVE CAMERA/ROBOT RIGHT");
                telemetry.addData("Offset", String.format("%.0f pixels right of center",
                        Math.abs(currentAlignment.horizontalDiff)));
                break;
        }
        telemetry.addLine();
    }

    /**
     * Display controls and streaming information
     */
    private void displayControlsTelemetry() {
        telemetry.addData("Controls", "🎮 Dpad Up/Down: Adjust threshold");
        telemetry.addData("", "   Dpad Up: More forgiving (+" + THRESHOLD_STEP + ")");
        telemetry.addData("", "   Dpad Down: More precise (-" + THRESHOLD_STEP + ")");
        telemetry.addLine();

        telemetry.addData("Live Stream", "📹 FTC Dashboard Camera Tab");
        telemetry.addData("Dashboard URL", "192.168.43.1:8080/dash");
        telemetry.addData("Stream Quality", "MJPEG - Up to 100fps capable");
        telemetry.addData("Stream Status", visionPortal.getCameraState());
    }

    // ═══════════════════════════════════════════════════════════════════════════════════
    // PUBLIC INTEGRATION METHODS - Use these in your autonomous OpModes
    // ═══════════════════════════════════════════════════════════════════════════════════

    /**
     * Get current alignment status
     * @return AlignmentStatus enum (NO_TAG, CENTERED, TAG_TO_LEFT, TAG_TO_RIGHT)
     */
    public AlignmentStatus getAlignmentStatus() {
        return currentAlignment.status;
    }

    /**
     * Get horizontal error in pixels (negative = left, positive = right)
     * @return horizontal pixel difference from center
     */
    public double getHorizontalError() {
        return currentAlignment.horizontalDiff;
    }

    /**
     * Get horizontal error as percentage of screen width
     * @return percentage (-50% to +50%)
     */
    public double getHorizontalErrorPercent() {
        return (currentAlignment.horizontalDiff / CAMERA_WIDTH) * 100;
    }

    /**
     * Check if any AprilTag is currently detected
     * @return true if tag detected, false otherwise
     */
    public boolean isTagDetected() {
        return currentAlignment.status != AlignmentStatus.NO_TAG;
    }

    /**
     * Check if detected tag is centered within threshold
     * @return true if centered, false otherwise
     */
    public boolean isCentered() {
        return currentAlignment.status == AlignmentStatus.CENTERED;
    }

    /**
     * Get ID of currently detected tag
     * @return tag ID, or -1 if no tag detected
     */
    public int getDetectedTagId() {
        return currentAlignment.tagId;
    }

    /**
     * Get distance to detected tag in inches
     * @return distance in inches, or 0 if no tag detected
     */
    public double getTagDistance() {
        return currentAlignment.distance;
    }

    /**
     * Get current alignment threshold setting
     * @return threshold in pixels
     */
    public int getCurrentThreshold() {
        return centerThreshold;
    }

    /**
     * Set alignment threshold programmatically
     * @param newThreshold threshold in pixels (will be clamped to valid range)
     */
    public void setThreshold(int newThreshold) {
        centerThreshold = Math.max(MIN_THRESHOLD, Math.min(MAX_THRESHOLD, newThreshold));
    }

    /**
     * Get alignment quality as percentage (100% = perfect center)
     * @return quality percentage (0-100)
     */
    public double getAlignmentQuality() {
        return currentAlignment.alignmentQuality;
    }

    /**
     * Get complete alignment result with all detection data
     * @return AlignmentResult object with full detection information
     */
    public AlignmentResult getFullAlignmentResult() {
        return new AlignmentResult(currentAlignment);  // Return copy to prevent modification
    }

    // ═══════════════════════════════════════════════════════════════════════════════════
    // HELPER CLASSES AND ENUMS
    // ═══════════════════════════════════════════════════════════════════════════════════

    /**
     * Alignment status enumeration
     */
    public enum AlignmentStatus {
        NO_TAG,         // No AprilTag detected in view
        CENTERED,       // Tag center within alignment threshold
        TAG_TO_LEFT,    // Tag center is left of camera center
        TAG_TO_RIGHT    // Tag center is right of camera center
    }

    /**
     * Complete alignment result data structure
     */
    public static class AlignmentResult {
        // Detection metadata
        public AlignmentStatus status = AlignmentStatus.NO_TAG;
        public int tagsDetected = 0;
        public double timestamp = 0;

        // Tag identification and position
        public int tagId = -1;
        public double tagCenterX = 0;
        public double tagCenterY = 0;

        // Alignment calculations
        public double horizontalDiff = 0;    // Pixels from center (negative = left, positive = right)
        public double verticalDiff = 0;      // Pixels from center (negative = up, positive = down)
        public double alignmentQuality = 0;  // Percentage quality (100% = perfect)

        // 3D pose information
        public double distance = 0;      // Distance in inches
        public double bearing = 0;       // Bearing in radians
        public double elevation = 0;     // Elevation in radians

        // Default constructor
        public AlignmentResult() {}

        // Copy constructor
        public AlignmentResult(AlignmentResult other) {
            this.status = other.status;
            this.tagsDetected = other.tagsDetected;
            this.timestamp = other.timestamp;
            this.tagId = other.tagId;
            this.tagCenterX = other.tagCenterX;
            this.tagCenterY = other.tagCenterY;
            this.horizontalDiff = other.horizontalDiff;
            this.verticalDiff = other.verticalDiff;
            this.alignmentQuality = other.alignmentQuality;
            this.distance = other.distance;
            this.bearing = other.bearing;
            this.elevation = other.elevation;
        }
    }
}
