package org.firstinspires.ftc.teamcode.overclock.globals;

import org.apache.commons.math3.filter.DefaultMeasurementModel;
import org.apache.commons.math3.filter.DefaultProcessModel;
import org.apache.commons.math3.filter.KalmanFilter;
import org.apache.commons.math3.filter.MeasurementModel;
import org.apache.commons.math3.filter.ProcessModel;
import org.apache.commons.math3.linear.Array2DRowRealMatrix;
import org.apache.commons.math3.linear.ArrayRealVector;
import org.apache.commons.math3.linear.RealMatrix;
import org.apache.commons.math3.linear.RealVector;

/**
 * A Kalman filter wrapper that fuses robot odometry and AprilTag position
 * measurements for FTC robotics. Tracks only x and y position (2D state).
 *
 * <p>The state vector is [x, y]. Both odometry and AprilTag detections are
 * treated as position measurements (z = [x, y]) and are fed through the
 * filter's correct() step. The predict() step assumes a simple identity
 * transition (the robot stays where it is unless a measurement says otherwise).
 *
 * <h3>How to tune</h3>
 * <ul>
 *   <li><b>processNoise</b> – how much you expect the true position to
 *       drift between updates. Larger values make the filter more responsive
 *       to new measurements but noisier. Start with 0.1 and increase if the
 *       filter feels sluggish.</li>
 *   <li><b>odometryNoise</b> – how much you distrust odometry. Typical
 *       FTC odometry might use 1.0–4.0 (in inches² or cm², matching your
 *       coordinate units).</li>
 *   <li><b>tagNoise</b> – how much you distrust AprilTag detections.
 *       AprilTags are usually more accurate at close range; 2.0–6.0 is a
 *       reasonable starting range.</li>
 * </ul>
 *
 * <h3>Usage pattern (inside your OpMode loop)</h3>
 * <pre>{@code
 *   PositionKalmanFilter kf = new PositionKalmanFilter(
 *       startX, startY,
 *       0.1,   // processNoise
 *       2.0,   // odometryNoise
 *       4.0    // tagNoise
 *   );
 *
 *   // Every loop iteration:
 *   kf.predictStep();                         // project state forward
 *   kf.updateOdometry(odoX, odoY);            // feed odometry reading
 *
 *   if (tagDetected) {
 *       kf.updateAprilTag(tagX, tagY);        // feed AprilTag reading
 *   }
 *
 *   double[] pos = kf.getPosition();          // [x, y]
 * }</pre>
 */
public class PositionKalmanFilter {

    // ---- Kalman filter instances (one per measurement source) ----
    // We use a single underlying KalmanFilter but swap measurement models
    // by rebuilding when needed. A simpler approach: keep ONE filter and
    // call correct() with different R matrices. Apache's API doesn't let
    // you change R on the fly, so we maintain two KalmanFilter objects that
    // share the same state. After every correct() on one, we synchronize
    // the other.
    //
    // Actually, the cleanest approach with Apache commons-math is to keep
    // a single filter and re-create the measurement model on each correct
    // call. But since DefaultMeasurementModel is lightweight, the real cost
    // is negligible.
    //
    // HOWEVER — the KalmanFilter class does not expose a setState() method,
    // so we cannot truly share state between two instances after the fact.
    //
    // The practical solution: maintain ONE KalmanFilter at a time and
    // rebuild it when switching measurement noise. We cache the current
    // state and covariance to carry them across rebuilds.

    // Matrices that stay constant
    private final RealMatrix A;  // state transition (identity)
    private final RealMatrix Q;  // process noise covariance
    private final RealMatrix H;  // measurement matrix (identity)
    // Measurement noise covariance for each source
    private final RealMatrix R_odometry;
    private final RealMatrix R_tag;
    private KalmanFilter filter;
    // The "active" measurement noise (whichever was used to build the current filter)
    private RealMatrix activeR;

    /**
     * Create a new position Kalman filter.
     *
     * @param initialX      starting x position
     * @param initialY      starting y position
     * @param processNoise  diagonal value for Q (process noise covariance)
     * @param odometryNoise diagonal value for R when updating with odometry
     * @param tagNoise      diagonal value for R when updating with AprilTag
     */
    public PositionKalmanFilter(double initialX, double initialY,
                                double processNoise,
                                double odometryNoise,
                                double tagNoise) {

        // State transition: identity (position doesn't change on its own)
        A = new Array2DRowRealMatrix(new double[][]{
                {1, 0},
                {0, 1}
        });

        // Process noise covariance
        Q = new Array2DRowRealMatrix(new double[][]{
                {processNoise, 0},
                {0, processNoise}
        });

        // Measurement matrix: we directly observe [x, y]
        H = new Array2DRowRealMatrix(new double[][]{
                {1, 0},
                {0, 1}
        });

        // Measurement noise covariances
        R_odometry = new Array2DRowRealMatrix(new double[][]{
                {odometryNoise, 0},
                {0, odometryNoise}
        });

        R_tag = new Array2DRowRealMatrix(new double[][]{
                {tagNoise, 0},
                {0, tagNoise}
        });

        // Initial state and covariance
        RealVector x0 = new ArrayRealVector(new double[]{initialX, initialY});
        RealMatrix P0 = new Array2DRowRealMatrix(new double[][]{
                {1, 0},
                {0, 1}
        });

        // Build the first filter instance with odometry noise as default
        activeR = R_odometry;
        filter = buildFilter(x0, P0, activeR);
    }

    /**
     * Build (or rebuild) a KalmanFilter with the given state, covariance,
     * and measurement noise.
     */
    private KalmanFilter buildFilter(RealVector state, RealMatrix errorCov, RealMatrix R) {
        // No control input, so B is null
        ProcessModel pm = new DefaultProcessModel(A, null, Q, state, errorCov);
        MeasurementModel mm = new DefaultMeasurementModel(H, R);
        return new KalmanFilter(pm, mm);
    }

    /**
     * Run the predict step. Call this once per loop iteration before any
     * measurement updates.
     */
    public void predictStep() {
        filter.predict();
    }

    /**
     * Update the filter with an odometry measurement.
     *
     * @param x odometry-reported x position
     * @param y odometry-reported y position
     */
    public void updateOdometry(double x, double y) {
        ensureMeasurementModel(R_odometry);
        filter.correct(new double[]{x, y});
    }

    /**
     * Update the filter with an AprilTag position measurement.
     *
     * @param x AprilTag-reported x position
     * @param y AprilTag-reported y position
     */
    public void updateAprilTag(double x, double y) {
        ensureMeasurementModel(R_tag);
        filter.correct(new double[]{x, y});
    }

    /**
     * If the active measurement noise doesn't match what we need,
     * rebuild the filter carrying over the current state and covariance.
     */
    private void ensureMeasurementModel(RealMatrix desiredR) {
        if (activeR != desiredR) {
            RealVector currentState = filter.getStateEstimationVector();
            RealMatrix currentP = filter.getErrorCovarianceMatrix();
            activeR = desiredR;
            filter = buildFilter(currentState, currentP, activeR);
        }
    }

    /**
     * Get the current estimated position.
     *
     * @return double array [x, y]
     */
    public double[] getPosition() {
        return filter.getStateEstimation();
    }

    /**
     * Get the current x estimate.
     */
    public double getX() {
        return filter.getStateEstimation()[0];
    }

    /**
     * Get the current y estimate.
     */
    public double getY() {
        return filter.getStateEstimation()[1];
    }

    /**
     * Get the current error covariance matrix (2×2).
     * Useful for diagnostics.
     */
    public double[][] getErrorCovariance() {
        return filter.getErrorCovariance();
    }

    /**
     * Pretty-print the current state for debugging.
     */
    @Override
    public String toString() {
        double[] pos = getPosition();
        double[][] P = getErrorCovariance();
        return String.format("Position(%.4f, %.4f)  P=[[%.4f, %.4f],[%.4f, %.4f]]",
                pos[0], pos[1], P[0][0], P[0][1], P[1][0], P[1][1]);
    }
}
