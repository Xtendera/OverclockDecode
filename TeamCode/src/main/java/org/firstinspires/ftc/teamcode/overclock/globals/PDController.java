package org.firstinspires.ftc.teamcode.overclock.globals;

public class PDController {
    private double kP;
    private double kD;

    private double setpoint;
    private double previousError;
    private long previousTimeNanos;
    private boolean hasPrevious;

    public PDController(double kP, double kD) {
        this.kP = kP;
        this.kD = kD;
    }

    public void setGains(double kP, double kD) {
        this.kP = kP;
        this.kD = kD;
    }

    public void setSetpoint(double setpoint) {
        this.setpoint = setpoint;
    }

    public double getSetpoint() {
        return setpoint;
    }

    /**
     * Calculate the PD output using the time since the last call.
     * If this is the first call after a reset, the derivative term is treated as zero.
     */
    public double calculate(double measurement) {
        long now = System.nanoTime();
        double error = setpoint - measurement;

        double derivative = 0.0;
        if (hasPrevious) {
            double dtSeconds = (now - previousTimeNanos) / 1e9;
            if (dtSeconds > 0.0) {
                derivative = (error - previousError) / dtSeconds;
            }
        }

        previousError = error;
        previousTimeNanos = now;
        hasPrevious = true;

        return kP * error + kD * derivative;
    }

    /**
     * Calculate the PD output when you already know the loop period.
     */
    public double calculate(double measurement, double dtSeconds) {
        double error = setpoint - measurement;
        double derivative = 0.0;
        if (dtSeconds > 0.0 && hasPrevious) {
            derivative = (error - previousError) / dtSeconds;
        }

        previousError = error;
        hasPrevious = true;
        return kP * error + kD * derivative;
    }

    public double calculate(double measurement, double setpoint, double dtSeconds) {
        this.setpoint = setpoint;
        return calculate(measurement, dtSeconds);
    }

    // Renamed to avoid clashing with the dtSeconds overload.
    public double calculateWithSetpoint(double measurement, double setpoint) {
        this.setpoint = setpoint;
        return calculate(measurement);
    }

    public void reset() {
        previousError = 0.0;
        previousTimeNanos = 0L;
        hasPrevious = false;
    }
}
