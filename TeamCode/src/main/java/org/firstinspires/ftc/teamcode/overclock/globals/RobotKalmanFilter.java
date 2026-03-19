package org.firstinspires.ftc.teamcode.overclock.globals;

import org.apache.commons.math3.filter.*;
import org.apache.commons.math3.linear.*;
import com.pedropathing.geometry.Pose;

public class RobotKalmanFilter {
    private final KalmanFilter filter;
    private final int STATE_SIZE = 6; // x, y, theta, vx, vy, vtheta

    // Measurement matrices
    private final RealMatrix H_ODOM; // Odometry measures position
    private final RealMatrix H_APRIL; // AprilTag measures position

    // Current state estimate
    private RealVector currentState;
    private RealMatrix currentCovariance;

    // Matrices retained by the filter for dynamic updates
    private final RealMatrix stateTransition;
    private final RealMatrix measurementNoise;

    // Noise parameters
    private double odomBaseNoise;
    private double odomDriftRate;
    private double aprilTagNoise;
    private long lastUpdateTime;
    private double totalDistance;

    // Store last FUSED pose for velocity calculation
    private Pose lastFusedPose;

    public RobotKalmanFilter(Pose initialPose,
                             double odomBaseNoise,
                             double odomDriftRate,
                             double aprilTagNoise) {
        this.odomBaseNoise = odomBaseNoise;
        this.odomDriftRate = odomDriftRate;
        this.aprilTagNoise = aprilTagNoise;
        this.totalDistance = 0.0;
        this.lastUpdateTime = System.currentTimeMillis();
        this.lastFusedPose = initialPose;

        // Initial state [x, y, theta, vx, vy, vtheta]
        currentState = MatrixUtils.createRealVector(new double[]{
                initialPose.getX(),
                initialPose.getY(),
                initialPose.getHeading(),
                0, 0, 0
        });

        // Initial covariance (low uncertainty at start)
        currentCovariance = MatrixUtils.createRealIdentityMatrix(STATE_SIZE);
        currentCovariance = currentCovariance.scalarMultiply(0.1);

        // Odometry measurement matrix (measures x, y, theta)
        H_ODOM = MatrixUtils.createRealMatrix(3, STATE_SIZE);
        H_ODOM.setEntry(0, 0, 1.0); // x
        H_ODOM.setEntry(1, 1, 1.0); // y
        H_ODOM.setEntry(2, 2, 1.0); // theta

        // AprilTag measurement matrix (measures x, y, theta)
        H_APRIL = MatrixUtils.createRealMatrix(3, STATE_SIZE);
        H_APRIL.setEntry(0, 0, 1.0); // x
        H_APRIL.setEntry(1, 1, 1.0); // y
        H_APRIL.setEntry(2, 2, 1.0); // theta

        // State transition matrix (constant velocity model)
        stateTransition = MatrixUtils.createRealIdentityMatrix(STATE_SIZE);

        // Process noise (low - we trust the model)
        RealMatrix Q = MatrixUtils.createRealIdentityMatrix(STATE_SIZE);
        Q = Q.scalarMultiply(0.01);

        // Initial measurement noise
        measurementNoise = MatrixUtils.createRealIdentityMatrix(3)
                .scalarMultiply(odomBaseNoise * odomBaseNoise);

        // Create the process model
        ProcessModel processModel = new DefaultProcessModel(stateTransition, null, Q,
                currentState, currentCovariance);

        // Create initial measurement model
        MeasurementModel measurementModel = new DefaultMeasurementModel(H_ODOM, measurementNoise);

        filter = new KalmanFilter(processModel, measurementModel);
    }

    /**
     * Update with odometry measurement from Pose
     * IMPORTANT: odomPose should be the current reading from your localizer,
     * which already includes the previously fused position if you called setCurrentPose()
     */
    public void updateWithOdometry(Pose odomPose) {
        long currentTime = System.currentTimeMillis();
        double dt = (currentTime - lastUpdateTime) / 1000.0;

        // Calculate velocity from change in FUSED position
        // This correctly handles the fact that odomPose already contains the fused position
        double dx = odomPose.getX() - lastFusedPose.getX();
        double dy = odomPose.getY() - lastFusedPose.getY();
        double dtheta = odomPose.getHeading() - lastFusedPose.getHeading();

        double vx = dt > 0 ? dx / dt : 0;
        double vy = dt > 0 ? dy / dt : 0;
        double vtheta = dt > 0 ? dtheta / dt : 0;

        // Track cumulative distance for drift calculation
        double distance = Math.sqrt(dx * dx + dy * dy);
        totalDistance += distance;

        lastUpdateTime = currentTime;

        // Calculate dynamic odometry noise (increases with distance)
        double dynamicNoise = odomBaseNoise + (odomDriftRate * totalDistance);
        double dynamicNoiseVar = dynamicNoise * dynamicNoise;
        measurementNoise.setEntry(0, 0, dynamicNoiseVar);
        measurementNoise.setEntry(1, 1, dynamicNoiseVar);
        measurementNoise.setEntry(2, 2, dynamicNoiseVar);

        // Update state transition for velocity
        stateTransition.setEntry(0, 3, dt); // x += vx * dt
        stateTransition.setEntry(1, 4, dt); // y += vy * dt
        stateTransition.setEntry(2, 5, dt); // theta += vtheta * dt

        // Update velocities in state
        currentState.setEntry(3, vx);
        currentState.setEntry(4, vy);
        currentState.setEntry(5, vtheta);

        // Predict step
        filter.predict();

        // Measurement vector from Pose
        RealVector z = MatrixUtils.createRealVector(new double[]{
                odomPose.getX(),
                odomPose.getY(),
                odomPose.getHeading()
        });

        // Correct step
        filter.correct(z);

        // Store current estimate
        currentState = MatrixUtils.createRealVector(filter.getStateEstimation());
        currentCovariance = MatrixUtils.createRealMatrix(filter.getErrorCovariance());

        // Update last fused pose for next iteration
        lastFusedPose = new Pose(
                currentState.getEntry(0),
                currentState.getEntry(1),
                currentState.getEntry(2)
        );
    }

    /**
     * Update with AprilTag measurement from Pose.
     * Acts as a second correction in the same time step — no extra predict.
     * AprilTag has higher variance but doesn't drift.
     */
    public void updateWithAprilTag(Pose aprilTagPose, double confidence) {
        // AprilTag noise inversely proportional to confidence
        // Higher confidence = lower noise
        double tagNoise = aprilTagNoise / Math.max(confidence, 0.1);
        double tagNoiseVar = tagNoise * tagNoise;
        measurementNoise.setEntry(0, 0, tagNoiseVar);
        measurementNoise.setEntry(1, 1, tagNoiseVar);
        measurementNoise.setEntry(2, 2, tagNoiseVar);

        // No predict here — updateWithOdometry already advanced the time step;

        // Measurement vector from Pose
        RealVector z = MatrixUtils.createRealVector(new double[]{
                aprilTagPose.getX(),
                aprilTagPose.getY(),
                aprilTagPose.getHeading()
        });

        // Correct step with AprilTag measurement
        filter.correct(z);

        // AprilTag sighting reduces accumulated drift uncertainty
        // Reset distance counter partially (tag confirms position)
        totalDistance *= 0.5;

        // Store current estimate
        currentState = MatrixUtils.createRealVector(filter.getStateEstimation());
        currentCovariance = MatrixUtils.createRealMatrix(filter.getErrorCovariance());

        // Update last fused pose for next iteration
        lastFusedPose = new Pose(
                currentState.getEntry(0),
                currentState.getEntry(1),
                currentState.getEntry(2)
        );
    }

    /**
     * Overload for AprilTag update without confidence parameter
     * Uses default confidence of 1.0
     */
    public void updateWithAprilTag(Pose aprilTagPose) {
        updateWithAprilTag(aprilTagPose, 1.0);
    }

    /**
     * Get current position estimate as a Pose
     */
    public Pose getPose() {
        return lastFusedPose.copy();
    }

    /**
     * Get current velocity estimate as a Pose (for compatibility)
     * Note: This represents velocity, not a position
     */
    public Pose getVelocity() {
        return new Pose(
                currentState.getEntry(3),  // vx
                currentState.getEntry(4),  // vy
                currentState.getEntry(5)   // vtheta
        );
    }

    /**
     * Get position uncertainty (standard deviation) for each component
     */
    public double[] getUncertainty() {
        return new double[]{
                Math.sqrt(currentCovariance.getEntry(0, 0)),  // x uncertainty
                Math.sqrt(currentCovariance.getEntry(1, 1)),  // y uncertainty
                Math.sqrt(currentCovariance.getEntry(2, 2))   // theta uncertainty
        };
    }

    /**
     * Get full state vector for debugging
     * [x, y, theta, vx, vy, vtheta]
     */
    public double[] getFullState() {
        return currentState.toArray();
    }

    /**
     * Get total accumulated distance (used for drift calculation)
     */
    public double getTotalDistance() {
        return totalDistance;
    }

    /**
     * Reset the filter (e.g., at match start or after relocalization)
     */
    public void reset(Pose initialPose) {
        currentState.setEntry(0, initialPose.getX());
        currentState.setEntry(1, initialPose.getY());
        currentState.setEntry(2, initialPose.getHeading());
        currentState.setEntry(3, 0);
        currentState.setEntry(4, 0);
        currentState.setEntry(5, 0);

        currentCovariance = MatrixUtils.createRealIdentityMatrix(STATE_SIZE);
        currentCovariance = currentCovariance.scalarMultiply(0.1);

        totalDistance = 0.0;
        lastFusedPose = initialPose;
        lastUpdateTime = System.currentTimeMillis();
    }

    /**
     * Check if position uncertainty has grown too large
     * Returns true if position is unreliable
     */
    public boolean isPositionUnreliable(double threshold) {
        double xUncertainty = Math.sqrt(currentCovariance.getEntry(0, 0));
        double yUncertainty = Math.sqrt(currentCovariance.getEntry(1, 1));
        double totalUncertainty = Math.sqrt(xUncertainty * xUncertainty +
                yUncertainty * yUncertainty);
        return totalUncertainty > threshold;
    }
}