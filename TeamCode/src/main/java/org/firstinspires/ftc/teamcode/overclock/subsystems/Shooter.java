package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.control.LowPassFilter;
import com.pedropathing.control.NoiseFilter;
import com.pedropathing.control.PIDFController;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathChain;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.FeedforwardTurretController;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

import java.util.Map;

public class
Shooter extends SubsystemBase {
    public static double ALPHA = 0.7;
    public static double BETA = 0.02;

    private final Robot robot = Robot.getInstance();
    private final InterpLUT velocityLut = new InterpLUT();
    private final InterpLUT hoodLut = new InterpLUT();
    private final InterpLUT timeLut = new InterpLUT();
    public final PIDFController turretController = new PIDFController(MConstants.TURRET_COEFF);
    FeedforwardTurretController turretFF = new FeedforwardTurretController(
            turretController,
            MConstants.TURRET_KV,
            MConstants.TURRET_KS
    );
    public double positionalOutput = 0.0d;
    public final LowPassFilter accelXFilter = new LowPassFilter(MConstants.LOWPASS_ACCEL_A);
    public final LowPassFilter accelYFilter = new LowPassFilter(MConstants.LOWPASS_ACCEL_A);

    public boolean isHolding = false;
    private boolean tracking = true;
    private boolean automaticTracking = false;

    // Hysteresis overlap to prevent turret flip-flopping at ±180°.
    // The turret can extend ~5° past 180° on either side before flipping.
    private static final double TURRET_OVERLAP_RAD = Math.toRadians(15.0);
    private double prevTurretError = 0.0;

    public double turretSet = 0.0f;
    public double turretOffset = 0.0f;

    public double targetShooterVelocity = 0.0d;

    private Pose setPose = new Pose();

    public Shooter() {

        for (Map.Entry<Double, Double> entry : MConstants.velTable) {
            velocityLut.add(entry.getKey(), entry.getValue());
        }
        velocityLut.createLUT();

        for (Map.Entry<Double, Double> entry : MConstants.hoodTable) {
            hoodLut.add(entry.getKey(), entry.getValue());
        }
        hoodLut.createLUT();

        for (Map.Entry<Double, Double> entry : MConstants.timeTable) {
            timeLut.add(entry.getKey(), entry.getValue());
        }
        timeLut.createLUT();

    }

    public void disableAutomatic() {
        automaticTracking = false;
    }

    public void enableAutomatic() {
        automaticTracking = true;
    }

    public void setSetPose(Pose pose) {
        setPose = pose;
    }

    public void setSetChain(PathChain chain) {
        setSetPose(new Pose (chain.endPoint().getX(), chain.endPoint().getY(), chain.getFinalHeadingGoal()));
    }

    public double getTurretCurrent() {
        return robot.turretMotor.getCurrent(CurrentUnit.MILLIAMPS);
    }

    public double getCurrent1() {
        return robot.shooterMotor.getCurrent(CurrentUnit.MILLIAMPS);
    }

    public double getCurrent2() {
        return robot.shooterMotor2.getCurrent(CurrentUnit.MILLIAMPS);
    }

    public long getTurretPos() {
        return robot.turretMotor.getCurrentPosition();
    }

    public double getTurretTargetPos() {
        return turretController.getTargetPosition();
    }

    public void toggleTracking() {
        tracking = !tracking;
    }

    public void setShooterVel(double shooterTPS) {
        targetShooterVelocity = shooterTPS;
        if (shooterTPS == 0) {
            robot.shooterMotor.stopMotor();
            robot.shooterMotor2.stopMotor();
            return;
        }
        updateShooterPower();

    }


    private double getClampedTime(double distance) {
        return timeLut.get(Math.max(MConstants.timeTable.get(0).getKey() + 0.001d, Math.min(MConstants.timeTable.get(MConstants.timeTable.size() - 1).getKey() - 0.001d, distance)));
    }

    public static class VelocityState {
        double xDiff, yDiff, distance, angularOffset;
    }

    // Gets the velocity-compensated distance based on iterative time compensation
    public VelocityState getCompState(double shooterX, double shooterY, double velocityX, double velocityY, double accelX, double accelY, double angularVelocity) {
        double newShooterX = shooterX;
        double newShooterY = shooterY;
        double angularOffset = 0.0d;

        for (int i = 0; i < 5; i++) {
            double xDiff = MConstants.goalPose().getX() - newShooterX;
            double yDiff = MConstants.goalPose().getY() - newShooterY;
            double currDistance = Math.hypot(xDiff, yDiff);
            double currTime = getClampedTime(currDistance);

            newShooterX = shooterX + (currTime * velocityX) + (0.5 * accelX * Math.pow(currTime, 2));
            newShooterY = shooterY + (currTime * velocityY) + (0.5 * accelY * Math.pow(currTime, 2));

            angularOffset = -(angularVelocity * currTime);
        }
        double xDiff = MConstants.goalPose().getX() - newShooterX;
        double yDiff = MConstants.goalPose().getY() - newShooterY;
        double distance = Math.hypot(xDiff, yDiff);

        VelocityState state = new VelocityState();
        state.xDiff = xDiff;
        state.yDiff = yDiff;
        state.distance = distance;
        state.angularOffset = 0;
        return state;
    }

    public void updateTurret(Pose rPose, VelocityState compState) {
        updateTurretInternal(rPose, compState);
    }

    private void updateTurretInternal(Pose rPose, VelocityState compState) {
        double heading = rPose.getHeading();

        double angleToTarget = Math.atan2(compState.yDiff, compState.xDiff) + compState.angularOffset;
        double turretError = angleToTarget - heading;
        // NormalizeupdateTurret to [-π, π] first
        turretError = Math.atan2(Math.sin(turretError), Math.cos(turretError));

        // Hysteresis: if the turret was on the positive side and the new error just
        // barely flipped negative (within the overlap zone), keep it on the positive
        // side (and vice versa). This prevents rapid flip-flopping near ±180°.
        if (prevTurretError > 0 && turretError < -(Math.PI - TURRET_OVERLAP_RAD)) {
            // Was positive, new angle is near -180°: wrap to positive side
            turretError += 2 * Math.PI;
            // Clamp so turret doesn't exceed its physical range (~195° = π + overlap)
            turretError = Math.min(turretError, Math.PI + TURRET_OVERLAP_RAD);
        } else if (prevTurretError < 0 && turretError > (Math.PI - TURRET_OVERLAP_RAD)) {
            // Was negative, new angle is near +180°: wrap to negative side
            turretError -= 2 * Math.PI;
            // Clamp so turret doesn't exceed its physical range
            turretError = Math.max(turretError, -(Math.PI + TURRET_OVERLAP_RAD));
        }

        prevTurretError = turretError;

//        newGoalX = angleToTarget;

        turretController.setCoefficients(MConstants.TURRET_COEFF);

        if (tracking) {
//            if (!Util.thres((int) (turretError * MConstants.TURRET_KP), robot.turretMotor.motorEx.getTargetPosition(), 5.0f)){
                turretSet = (int) (turretError * MConstants.TURRET_KP);
//            }
        } else {
            turretSet = 0;

        }

        turretFF.setKV(MConstants.TURRET_KV);
        turretFF.setKS(MConstants.TURRET_KS);

        double currentPos = robot.turretMotor.getCurrentPosition();
        double target = turretSet + turretOffset;

        double pidOutput = turretFF.update(currentPos, target);

        double speedCap = Math.abs(target - currentPos) / MConstants.RAMP_DOWN_TICKS;
        speedCap = Math.max(speedCap, 0.008d);  // Don't cap below min
        speedCap = Math.min(speedCap, 1.0d);

        robot.turretMotor.motorEx.setPower(Math.max(-speedCap, Math.min(speedCap, pidOutput)));

//        turretVelController.updatePosition(robot.turretMotor.getCorrectedVelocity());
//        positionalOutput = Math.round((turretController.run() / 20)) * 20;

//        turretVelController.setTargetPosition(Math.round((positionalOutput / 20)) * 20);

//        robot.turretMotor.motorEx.setPositionPIDFCoefficients(MConstants.TURRET_DEF_COEFF.p);
//        robot.turretMotor.motorEx.setVelocityPIDFCoefficients(MConstants.TURRET_DEF_VEL_COEFF.p, MConstants.TURRET_DEF_VEL_COEFF.i, MConstants.TURRET_DEF_VEL_COEFF.d, MConstants.TURRET_DEF_VEL_COEFF.f);

//        robot.turretMotor.motorEx.setTargetPosition((int) (turretSet + turretOffset));
//        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        robot.turretMotor.motorEx.setPower(1.0f);
//        robot.turretMotor.motorEx.setPower(turretController.run());
    }

    private double getShooterPower() {
        double target = Math.round(getTargetVel() / 20) * 20;
        double current = getCurrVel();
        if (current < (target - MConstants.SHOOTER_BANG_THRESHOLD)) {
            return 1.0d;
        } else if (current > (target + MConstants.SHOOTER_BANG_NEG_THRESHOLD)) {
            return -1.0d;
        }

        return 0.0d;
    }


//    private double getShooterPower() {
//        shooterController.setCoefficients(MConstants.SHOOTER_COEFF);
//        shooterController.setTargetPosition(getTargetVel());
//        shooterController.updatePosition(getCurrVel());
//
//        return shooterController.run() + (getTargetVel() * MConstants.SHOOTER_KV) + MConstants.SHOOTER_KS;
//    }

    public void updateShooterPower() {

        robot.shooterMotor.set(getShooterPower());
        robot.shooterMotor2.set(getShooterPower());
    }

    boolean runUpdate = true;

    public void update(Pose rPose, double velocityX, double velocityY, Vector accel) {
        update(rPose, velocityX, velocityY, accel,0.0d, true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, Vector accel, double angularVelocity) {
        update(rPose, velocityX, velocityY, accel, angularVelocity, true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, boolean shootOnMove) {
        update(rPose, velocityX, velocityY, new Vector(), 0.0d, true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, Vector accel, double angularVelocity, boolean shootOnMove) {

        if (!automaticTracking) {
            velocityX = 0;
            velocityY = 0;
            rPose = setPose.copy();
        }

        if (!runUpdate) {
            return;
        }

        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

        double shooterX = robotX + 1.7135 * Math.cos(heading) - (-2.252) * Math.sin(heading);
        double shooterY = robotY + 1.7135 * Math.sin(heading) + (-2.252) * Math.cos(heading);

        if (!shootOnMove) {
            velocityX = 0;
            velocityY = 0;
        }

        accelXFilter.update(accel.getXComponent(), 0.0d);
        accelYFilter.update(accel.getYComponent(), 0.0d);

        VelocityState compState = getCompState(shooterX, shooterY, velocityX, velocityY, accelXFilter.getState(), accelYFilter.getState(), angularVelocity);

        if (!tracking) {
            compState.distance = 99.0f;
        }

        updateTurretInternal(rPose, compState);


        double clampedDistance = Math.max(MConstants.velTable.get(0).getKey() + 0.1d, Math.min(compState.distance, MConstants.velTable.get(MConstants.velTable.size() - 1).getKey() - 0.1d));

        targetShooterVelocity = velocityLut.get(clampedDistance);

        updateShooterPower();
        robot.hoodServo.set(hoodLut.get(clampedDistance));

    }

    public double getTargetVel() {
        return targetShooterVelocity;
    }

    public double getCurrVel() {
        return robot.shooterMotor.getCorrectedVelocity();
    }
    public void setPower(Double power) {
        robot.shooterMotor.set(power);
        robot.shooterMotor2.set(power);
    }

    public void setGate(Double pos) {
        isHolding = false;
        robot.gateServo.set(pos);
    }

    public void setKicker(Double speed) {
        robot.kickerServo.set(speed);
    }

    public Double getGate() {
        return robot.gateServo.get();
    }

    public static class AlphaBetaFilter implements NoiseFilter {
        private double x, v;
        private boolean initialized = false;
        private long lastTime;

        @Override
        public void update(double updateData, double updateProjection) {
            long currentTime = System.currentTimeMillis();
            if (!initialized) {
                x = updateData;
                v = 0;
                lastTime = currentTime;
                initialized = true;
                return;
            }
            double dt = (currentTime - lastTime) / 1000.0;
            if (dt <= 0) return;

            // Predict
            double x_pred = x + v * dt;

            // Innovation
            double r = updateData - x_pred;

            // Update
            x = x_pred + ALPHA * r;
            v = v + (BETA / dt) * r;

            lastTime = currentTime;
        }

        @Override
        public double getState() {
            return x;
        }

        @Override
        public void reset(double startState, double startVariance, double startErrorVariance) {
            x = startState;
            v = 0;
            initialized = true;
            lastTime = System.currentTimeMillis();
        }
    }
}
