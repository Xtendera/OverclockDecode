package org.firstinspires.ftc.teamcode.overclock.globals;

import com.pedropathing.control.PIDFController;
import com.pedropathing.util.Timer;

public class FeedforwardTurretController {

    private final PIDFController positionController;
    private final Timer timer;

    private double kV;   // velocity feedforward gain
    private double kS;   // static friction feedforward (minimum power to move)

    private double lastTarget;
    private double lastTime;
    private boolean initialized = false;

    public FeedforwardTurretController(PIDFController positionController,
                                       double kV, double kS) {
        this.positionController = positionController;
        this.timer = new Timer();
        this.kV = kV;
        this.kS = kS;
    }

    /**
     * Call every loop cycle.
     *
     * @param currentPos current encoder position
     * @param target     live target position (changes each cycle)
     * @return motor power
     */
    public double update(double currentPos, double target) {
        double output;

        if (!initialized) {
            // First cycle — no previous data to compute velocity from
            lastTarget = target;
            lastTime = timer.getElapsedTimeSeconds();
            initialized = true;

            // PID only for the first cycle
            positionController.updatePosition(currentPos);
            positionController.setTargetPosition(target);
            return positionController.run();
        }

        double now = timer.getElapsedTimeSeconds();
        double dt = now - lastTime;

        // Estimate how fast the target is moving
        double targetVel = 0;
        if (dt > 1e-6) {
            targetVel = (target - lastTarget) / dt;
        }

        // PID on position error
        positionController.updatePosition(currentPos);
        positionController.setTargetPosition(target);
        double pidOutput = positionController.run();

        // Feedforward: velocity term + static friction term
        double ff = kV * targetVel;
        if (Math.abs(target - currentPos) > 1e-3) {
            ff += kS * Math.signum(target - currentPos);
        }

        output = pidOutput + ff;

        lastTarget = target;
        lastTime = now;

        return output;
    }

    public void reset() {
        initialized = false;
        timer.resetTimer();
    }

    public void setKV(double kV) {
        this.kV = kV;
    }

    public void setKS(double kS) {
        this.kS = kS;
    }
}