package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.control.LowPassFilter;
import com.pedropathing.control.PIDFController;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.FeedforwardTurretController;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.globals.Util;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

public class
Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();
    private final InterpLUT velocityLut = new InterpLUT();
    private final InterpLUT hoodLut = new InterpLUT();
    private final InterpLUT timeLut = new InterpLUT();
    public final PIDFController turretController = new PIDFController(MConstants.TURRET_COEFF);
    FeedforwardTurretController turretFF = new FeedforwardTurretController(
            turretController,
            MConstants.TURRET_KV,  // kV — start with ~1/maxTicksPerSec
            MConstants.TURRET_KS     // kS — small nudge to overcome static friction
    );
    public double positionalOutput = 0.0d;
//    public final PIDFController turretVelController = new PIDFController(MConstants.TURRET_VEL_COEFF);
//    public final PIDFController shooterController = new PIDFController(MConstants.SHOOTER_COEFF);

//    public final LowPassFilter velXFilter = new LowPassFilter(MConstants.LOWPASS_VELOCITY_A);
//    public final LowPassFilter velYFilter = new LowPassFilter(MConstants.LOWPASS_VELOCITY_A);
    public final LowPassFilter accelXFilter = new LowPassFilter(MConstants.LOWPASS_ACCEL_A);
    public final LowPassFilter accelYFilter = new LowPassFilter(MConstants.LOWPASS_ACCEL_A);
    public long lastLoop = System.currentTimeMillis();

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

    // 139.1d, 1407.3d, 0.6983, 0.82t

    ArrayList<Map.Entry<Double, Double>> velPairs = new ArrayList<>(
            List.of(
                    Map.entry(64.9d, 1071.1d),
                    Map.entry(82.5d, 1120.9d),
                    Map.entry(87.1d, 1135.0d),
                    Map.entry(97.0d, 1160.0d),
                    Map.entry(105.0d, 1200.0d),
//                    Map.entry(113.0d, 1235.7d),
                    Map.entry(113.8d, 1280.0d),
                    Map.entry(122.3d, 1360.5d),
                    Map.entry(139.3d, 1404.3d),
                    Map.entry(149.6d, 1470.0d),
                    Map.entry(155d, 1520.0d)
            ) //added 20 to each number
    );

    ArrayList<Map.Entry<Double, Double>> hoodPairs = new ArrayList<>(
            List.of(
                    Map.entry(64.9d, 0.7761d),
                    Map.entry(82.5d, 0.7638d),
                    Map.entry(87.1d, 0.7550d),
                    Map.entry(97.0d, 0.7411d),
                    Map.entry(113.0d,0.76d),
                    Map.entry(122.3d, 0.7138d),
                    Map.entry(139.3d, 0.7d),
                    Map.entry(149.6d, 0.69d),
                    Map.entry(155d, 0.69d)

            )
    );

    ArrayList<Map.Entry<Double, Double>> timePairs = new ArrayList<>(
            java.util.Arrays.asList(
//                    new java.util.AbstractMap.SimpleEntry<>(60.418d, 0.52d),
//                    new java.util.AbstractMap.SimpleEntry<>(75.217d, 0.66d),
//                    new java.util.AbstractMap.SimpleEntry<>(85.34d, 0.74d),
//                    new java.util.AbstractMap.SimpleEntry<>(86.529d, 0.64d),
//                    new java.util.AbstractMap.SimpleEntry<>(101.752d, 0.75d),
//                    new java.util.AbstractMap.SimpleEntry<>(122.233d, 0.7d),
//                    new java.util.AbstractMap.SimpleEntry<>(143.94d, 0.78d),

                    new java.util.AbstractMap.SimpleEntry<>(60.418d, 0.52d),
                    new java.util.AbstractMap.SimpleEntry<>(75.217d, 0.66d),
                    new java.util.AbstractMap.SimpleEntry<>(85.34d, 0.74d),
                    new java.util.AbstractMap.SimpleEntry<>(86.529d, 0.64d),
                    new java.util.AbstractMap.SimpleEntry<>(101.752d, 0.75d),
                    new java.util.AbstractMap.SimpleEntry<>(122.233d, 0.77d),
                    new java.util.AbstractMap.SimpleEntry<>(143.94d, 0.875d)

//                    new java.util.AbstractMap.SimpleEntry<>(160.6d, 0.81d)
            )
    );

    public Shooter() {

        for (Map.Entry<Double, Double> entry : velPairs) {
            velocityLut.add(entry.getKey(), entry.getValue());
        }
        velocityLut.createLUT();

        for (Map.Entry<Double, Double> entry : hoodPairs) {
            hoodLut.add(entry.getKey(), entry.getValue());
        }
        hoodLut.createLUT();

        for (Map.Entry<Double, Double> entry : timePairs) {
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
//        return robot.turretMotor.motorEx.getTargetPosition();
//        return (long) turretController.getSetpoint();
        return turretController.getTargetPosition();
    }

//    public void disableTracking() {
//        tracking = false;
//    }
//
//    public void enableTracking() {
//        tracking = true;
//    }
//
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
        return timeLut.get(Math.max(timePairs.get(0).getKey() + 0.001d, Math.min(timePairs.get(timePairs.size() - 1).getKey() - 0.001d, distance)));
    }

    public static class VelocityState {
        double xDiff, yDiff, distance;
    }

    // Gets the velocity-compensated distance based on iterative time compensation
    public VelocityState getCompState(double shooterX, double shooterY, double velocityX, double velocityY, double accelX, double accelY) {
        double newShooterX = shooterX;
        double newShooterY = shooterY;

        for (int i = 0; i < 5; i++) {
            double xDiff = MConstants.goalPose().getX() - newShooterX;
            double yDiff = MConstants.goalPose().getY() - newShooterY;
            double currDistance = Math.hypot(xDiff, yDiff);
            double currTime = getClampedTime(currDistance);

            newShooterX = shooterX + (currTime * velocityX) + (0.5 * accelX * Math.pow(currTime, 2));
            newShooterY = shooterY + (currTime * velocityY) + (0.5 * accelY * Math.pow(currTime, 2));
        }
        double xDiff = MConstants.goalPose().getX() - newShooterX;
        double yDiff = MConstants.goalPose().getY() - newShooterY;
        double distance = Math.hypot(xDiff, yDiff);

        VelocityState state = new VelocityState();
        state.xDiff = xDiff;
        state.yDiff = yDiff;
        state.distance = distance;
        return state;
    }

    public void updateTurret(Pose rPose, VelocityState compState) {
        updateTurretInternal(rPose, compState);
    }

    private void updateTurretInternal(Pose rPose, VelocityState compState) {
        double heading = rPose.getHeading();


//        newGoalY = Math.atan2(compState.yDiff, compState.xDiff);

        double angleToTarget = Math.atan2(compState.yDiff, compState.xDiff);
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

//        turretController.updatePosition(robot.turretMotor.getCurrentPosition());
//        turretController.setTargetPosition(turretSet + turretOffset);

        turretFF.setKV(MConstants.TURRET_KV);
        turretFF.setKS(MConstants.TURRET_KS);

        double currentPos = robot.turretMotor.getCurrentPosition();
        double target = turretSet + turretOffset;
        robot.turretMotor.motorEx.setPower(turretFF.update(currentPos, target));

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
        if (getCurrVel() < ((Math.round(getTargetVel() / 20) * 20) - MConstants.SHOOTER_BANG_THRESHOLD)) {
            return 1.0d;
        } else if (getCurrVel() > ((Math.round(getTargetVel() / 20) * 20) + MConstants.SHOOTER_BANG_THRESHOLD)) {
            return 0.0d;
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
        update(rPose, velocityX, velocityY, accel, true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, boolean shootOnMove) {
        update(rPose, velocityX, velocityY, new Vector(), true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, Vector accel, boolean shootOnMove) {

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

//        double prevVelX = velXFilter.getState();
//        double prevVelY = velYFilter.getState();

//        velXFilter.update(velocityX, 0.0d);
//        velYFilter.update(velocityY, 0.0d);

//        double deltaTime = (double) (System.currentTimeMillis() - lastLoop) / 1000;
//        lastLoop = System.currentTimeMillis();

//        double accelX = (velXFilter.getState() - prevVelX) / deltaTime;
//        double accelY = (velYFilter.getState() - prevVelY) / deltaTime;

        accelXFilter.update(accel.getXComponent(), 0.0d);
        accelYFilter.update(accel.getYComponent(), 0.0d);

        VelocityState compState = getCompState(shooterX, shooterY, velocityX, velocityY, accelXFilter.getState(), accelYFilter.getState());

        if (!tracking) {
            compState.distance = 99.0f;
        }

        updateTurretInternal(rPose, compState);


        double clampedDistance = Math.max(velPairs.get(0).getKey() + 0.001d, Math.min(compState.distance, velPairs.get(velPairs.size() - 1).getKey() - 0.001d));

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
}
