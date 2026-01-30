package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.PDController;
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

    public final PDController turretController = new PDController(MConstants.TURRET_COEFF.p, MConstants.TURRET_COEFF.d);

    public boolean isHolding = false;
    public boolean tracking = true;
    public double newGoalX = 0;
    public double newGoalY = 0;


    public double turretSet = 0.0f;

    public double initialCurrent = 0.0d;

    public double targetShooterVelocity = 0.0d;

    ArrayList<Map.Entry<Double, Double>> velPairs = new ArrayList<>(
            List.of(
                    Map.entry(74.4845d, 1050d),
                    Map.entry(92.5601d, 1190d),
                    Map.entry(94.1017d, 1230d),
                    Map.entry(105.4048d, 1280d),
                    Map.entry(107.6876d, 1330d),
                    Map.entry(138.3408d, 1410d),
                    Map.entry(151.3263d, 1450d),
                    Map.entry(175.7764d, 1500d)
//                    Map.entry(141.1215d, 1459d),
//                    Map.entry(160.2730d, 1571d),
//                    Map.entry(182.7195d, 1639d)
            )
    );

    ArrayList<Map.Entry<Double, Double>> hoodPairs = new ArrayList<>(
            List.of(
                    Map.entry(74.4845d, 0.3644d),
                    Map.entry(92.5601d, 0.3811d),
                    Map.entry(94.1017d, 0.3700d),
                    Map.entry(105.4048d, 0.4494d),
                    Map.entry(107.6876d, 0.4694d),
                    Map.entry(138.3408d, 0.4833d),
                    Map.entry(151.3263d, 0.4827d),
                    Map.entry(175.7764d, 0.4694d)
            )
    );

    public Shooter() {
//        velocityLut.add(40.21187f, 994.93333f * 1.35);
//        velocityLut.add(64.9327f, 1380.9333f);
//        velocityLut.add(90.34973f, 1700);
//        velocityLut.add(99.0683f, 1750);
//        velocityLut.add(124.9044f, 1880);
//        velocityLut.add(139.5629f, 1916);
//        velocityLut.add(159.5383f, 2000);
//        velocityLut.createLUT();

//        velocityLut.add(40.21187f, 994.93333f);
//        velocityLut.add(64.9327f, 1066.9333f);
//        velocityLut.add(90.34973f, 1214.0156f);
//        velocityLut.add(99.0683f, 1241.0156f);
//        velocityLut.add(124.9044f, 1371.9215f);
//        velocityLut.add(139.5629f, 1478.5725f);
//        velocityLut.add(159.5383f, 1559.988f);
//        velocityLut.createLUT();

        for (Map.Entry<Double, Double> entry : velPairs) {
            velocityLut.add(entry.getKey(), entry.getValue());
        }
        velocityLut.createLUT();

        for (Map.Entry<Double, Double> entry : hoodPairs) {
            hoodLut.add(entry.getKey(), entry.getValue());
        }
        hoodLut.createLUT();

//        hoodLut.add(40.21187f, 0.3f);
//        hoodLut.add(64.9327f, 0.34f);
//        hoodLut.add(90.34973f, 0.37f);
//        hoodLut.add(99.0683f, 0.38f);
//        hoodLut.add(124.9044f, 0.385f);
//        hoodLut.add(139.5629f, 0.406f);
//        hoodLut.add(159.5383f, 0.406f);
//        hoodLut.createLUT();

//        hoodLut.add(40.21187f, 0.3f);
//        hoodLut.add(64.9327f, 0.34f);
//        hoodLut.add(90.34973f, 0.37f);
//        hoodLut.add(99.0683f, 0.38f);
//        hoodLut.add(124.9044f, 0.385f);
//        hoodLut.add(139.5629f, 0.406f);
//        hoodLut.add(159.5383f, 0.426f);
//        hoodLut.createLUT();
    }

    public void setInitialCurrent() {
        initialCurrent = robot.shooterMotor.getCurrent(CurrentUnit.MILLIAMPS);
    }

    public double getInitialCurrent() {
        return initialCurrent;
    }

    public double getCurrent() {
        return robot.shooterMotor.getCurrent(CurrentUnit.MILLIAMPS);
    }

    public long getTurretPos() {
        return robot.turretMotor.getCurrentPosition();
    }

    public long getTurretTargetPos() {
        return robot.turretMotor.motorEx.getTargetPosition();
    }

    public void disableTracking() {
        tracking = false;
    }

    public void enableTracking() {
        tracking = true;
    }

    public void setShooterVel(double shooterTPS) {
//        robot.shooterMotor.motorEx.setVelocity(Math.min(Math.max(shooterTPS, 0), MConstants.MAX_SHOOTER_TPS));
//        robot.shooterMotor.setVelocity(Math.min(Math.max(shooterTPS, 0), MConstants.MAX_SHOOTER_TPS));
//        robot.shooterMotor.set(1.0f);
        targetShooterVelocity = shooterTPS;
        if (shooterTPS == 0) {
            robot.shooterMotor.stopMotor();
            return;
        }
        updateShooterPower();

    }

    public void updateTurret(Pose rPose, double velocityX, double velocityY) {
        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

//        double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
//        double shooterY = robotY - (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));
//
        double shooterX = robotX;
        double shooterY = robotY;

        updateTurret(rPose, velocityX, velocityY, shooterX, shooterY);
    }

    private void updateTurret(Pose rPose, double velocityX, double velocityY, double shooterX, double shooterY) {
        turretController.setGains(MConstants.TURRET_COEFF.p, MConstants.TURRET_COEFF.d);
//        double robotX = rPose.getX();
//        double robotY = rPose.getY();
        double heading = rPose.getHeading();

//        double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
//        double shooterY = robotY - (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));

//        double shooterX = robotX;
//        double shooterY = robotY;

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double xDiff = (goalPose.getX() - (velocityX * MConstants.FLYWHEEL_FF)) - shooterX;
        double yDiff = (goalPose.getY() - (velocityY * MConstants.FLYWHEEL_FF)) - shooterY;
//        double compDistance = Math.hypot(xDiff, yDiff);

        newGoalY = Math.atan2(yDiff, xDiff);;

        // Iterative compensation


        double angleToTarget = Math.atan2(yDiff, xDiff);
        double turretError = angleToTarget - heading;
        turretError = Math.atan2(Math.sin(turretError), Math.cos(turretError));

        newGoalX = angleToTarget;

//        turretController.setCoefficients(MConstants.TURRET_COEFF);

        if (tracking) {
//            turretController.setSetPoint((int) (turretError * MConstants.TURRET_KP));
            if (!Util.thres((int) (turretError * MConstants.TURRET_KP), robot.turretMotor.motorEx.getTargetPosition(), 5.0f)){
                robot.turretMotor.motorEx.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
//                robot.turretMotor.set(turretController.calculateWithSetpoint(robot.turretMotor.getCurrentPosition(), (int) (turretError * MConstants.TURRET_KP)));
            }
        } else {
//            robot.turretMotor.set(turretController.calculateWithSetpoint(robot.turretMotor.getCurrentPosition(), 0.0d));
//            turretController.setSetPoint(0);
            robot.turretMotor.motorEx.setTargetPosition(0);

        }

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.turretMotor.motorEx.setPower(1.0f);

//        currTurretTarget = (int) turretController.getSetPoint();

//        turretSet = turretController.calculate(robot.turretMotor.getCurrentPosition());
//        robot.turretMotor.set(turretSet);
    }

    private double getShooterPower() {
        return (MConstants.SHOOTER_KV * getTargetVel()) + (MConstants.SHOOTER_P * (getTargetVel() - getCurrVel())) + MConstants.SHOOTER_KS;
    }

    public void updateShooterPower() {
        robot.shooterMotor.set(getShooterPower());
    }

    boolean runUpdate = true;


    //tracking + prediction

    public void update(Pose rPose, double velocityX, double velocityY) {

        if (!runUpdate) {
            return;
        }

        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

//        double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
//        double shooterY = robotY - (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));

        double shooterX = robotX;
        double shooterY = robotY;

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double xDiff = (goalPose.getX() - (velocityX * MConstants.FLYWHEEL_FF)) - shooterX;
        double yDiff = (goalPose.getY() - (velocityY * MConstants.FLYWHEEL_FF)) - shooterY;
        double compDistance = Math.hypot(xDiff, yDiff);

        updateTurret(rPose, velocityX, velocityY, shooterX, shooterY);

        double clampedDistance = Math.max(velPairs.get(0).getKey() + 0.001d, Math.min(compDistance, velPairs.get(velPairs.size() - 1).getKey() - 0.001d));

        //the pid controller for shooter
        // shooterController.setSetPoint(Math.round(velocityLut.get(clampedDistance) / 20) * 20);

        //bang bang controller
//        if (robot.shooterMotor.getCorrectedVelocity() < ((Math.round(velocityLut.get(clampedDistance) / 20) * 20) - MConstants.SHOOTER_TPS_THRESHOLD)) {
//            robot.shooterMotor.set(1.0f);
//        } else if (robot.shooterMotor.getCorrectedVelocity() > ((Math.round(velocityLut.get(clampedDistance) / 20) * 20) + MConstants.SHOOTER_TPS_THRESHOLD)) {
//            robot.shooterMotor.set(0.0f);
//        }
        targetShooterVelocity = velocityLut.get(clampedDistance);

        updateShooterPower();

//        robot.shooterMotor.set(shooterController.calculate(getCurrVel()));
//        updateShooterPower();
        robot.hoodServo.set(hoodLut.get(clampedDistance));

    }

    public double getTargetVel() {
        return targetShooterVelocity;
    }

    public double getCurrVel() {
        return robot.shooterMotor.getCorrectedVelocity();
    }
    public void setPower(Double power) {
//        robot.shooterMotor.setRunMode(Motor.RunMode.RawPower);
        robot.shooterMotor.set(power);
    }

//    public void toggleShooter() {
//        toggleShooter(shooterController.getSetPoint());
//    }

//    public void toggleShooter(double shooterTPS) {
//        if (shooterController.getSetPoint() != shooterTPS) {
//            setShooterVel(shooterTPS);
//        } else {
//            setShooterVel(MConstants.IDLE_SHOOTER_TPS);
//        }
//    }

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
