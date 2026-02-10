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
    private final InterpLUT timeLut = new InterpLUT();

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
                    Map.entry(64.9d, 1051.1d),
                    Map.entry(82.5d, 1126.9d),
                    Map.entry(87.1d, 1133.0d),
                    Map.entry(97.0d, 1205.9d),
                    Map.entry(113.0d, 1235.7d),
                    Map.entry(113.8d, 1322.0d),
                    Map.entry(122.3d, 1386.5d),
                    Map.entry(139.3d, 1444.3d),
                    Map.entry(149.6d, 1469.0d)
            )
    );

    ArrayList<Map.Entry<Double, Double>> hoodPairs = new ArrayList<>(
            List.of(
                    Map.entry(64.9d, 0.7661d),
                    Map.entry(82.5d, 0.7538d),
                    Map.entry(87.1d, 0.7500d),
                    Map.entry(97.0d, 0.7411d),
                    Map.entry(113.0d,0.7272d),
                    Map.entry(113.8d, 0.7022d),
                    Map.entry(122.3d, 0.7038d),
                    Map.entry(139.3d, 0.7177d),
                    Map.entry(149.6d, 0.7472d)

            )
    );

    ArrayList<Map.Entry<Double, Double>> timePairs = new ArrayList<>(
            List.of(
                    Map.entry(47.39d, 0.6d),
                    Map.entry(60.23d, 0.56d),
                    Map.entry(73.09d, 0.67d),
                    Map.entry(79.0d, 0.76d),
                    Map.entry(98.63d, 0.75d), //
                    Map.entry(106.0d, 0.82d),
                    Map.entry(126.7d, 0.92d),
                    Map.entry(140.15d, 0.92d),
                    Map.entry(155.0d, 0.92d)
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

        for (Map.Entry<Double, Double> entry : timePairs) {
            timeLut.add(entry.getKey(), entry.getValue());
        }
        timeLut.createLUT();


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

        double shooterX = robotX + 1.7135 * Math.cos(heading) - (-2.252) * Math.sin(heading);
        double shooterY = robotY + 1.7135 * Math.sin(heading) + (-2.252) * Math.cos(heading);

//        double shooterX = robotX;
//        double shooterY = robotY;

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

        double compDistance = Math.hypot(shooterX, shooterY);

        double clampedTime = timeLut.get(Math.max(timePairs.get(0).getKey() + 0.001d, Math.min(timePairs.get(timePairs.size() - 1).getKey() - 0.001d, compDistance)));

        //        double xDiff = (goalPose.getX() - (velocityX * clampedTime)) - shooterX;
        //        double yDiff = (goalPose.getY() - (velocityY * clampedTime)) - shooterY;

        double xDiff = (goalPose.getX() - (velocityX * MConstants.FLYWHEEL_FF)) - shooterX;
        double yDiff = (goalPose.getY() - (velocityY * MConstants.FLYWHEEL_FF)) - shooterY;
//        double compDistance = Math.hypot(xDiff, yDiff);

        newGoalY = Math.atan2(yDiff, xDiff);;

        double angleToTarget = Math.atan2(yDiff, xDiff);
        double turretError = angleToTarget - heading;
        turretError = Math.atan2(Math.sin(turretError), Math.cos(turretError));

        newGoalX = angleToTarget;

//        turretController.setCoefficients(MConstants.TURRET_COEFF);

//        turretController.setGains(MConstants.TURRET_COEFF.p, MConstants.TURRET_COEFF.d);

        if (tracking) {
//            turretController.setSetPoint((int) (turretError * MConstants.TURRET_KP));
            if (!Util.thres((int) (turretError * MConstants.TURRET_KP), robot.turretMotor.motorEx.getTargetPosition(), 5.0f)){
                turretSet = (int) (turretError * MConstants.TURRET_KP);
                robot.turretMotor.motorEx.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
//                robot.turretMotor.motorEx.setPower(turretController.calculateWithSetpoint(robot.turretMotor.getCurrentPosition(), (int) (turretError * MConstants.TURRET_KP)));
            }
        } else {
//            robot.turretMotor.motorEx.setPower(turretController.calculateWithSetpoint(robot.turretMotor.getCurrentPosition(), 0.0d));
//            turretController.setSetPoint(0);
            turretSet = 0;
            robot.turretMotor.motorEx.setTargetPosition(0);

        }

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.turretMotor.motorEx.setPower(1.0f);

//        currTurretTarget = (int) turretController.getSetPoint();

//        turretSet = turretController.calculate(robot.turretMotor.getCurrentPosition());
//        robot.turretMotor.set(turretSet);
    }

//    private double getShooterPower() {
//        return (MConstants.SHOOTER_KV * getTargetVel()) + (MConstants.SHOOTER_P * (getTargetVel() - getCurrVel())) + MConstants.SHOOTER_KS;
//    }

    private double getShooterPower() {
        if (getCurrVel() < ((Math.round(getTargetVel() / 20) * 20) - MConstants.SHOOTER_BANG_THRESHOLD)) {
            return 1.0d;
        } else if (getCurrVel() > ((Math.round(getTargetVel() / 20) * 20) + MConstants.SHOOTER_BANG_THRESHOLD)) {
            return 0.0d;
        }
        return 0.0d;
    }

    public void updateShooterPower() {
        robot.shooterMotor.set(getShooterPower());
    }

    boolean runUpdate = true;


    //tracking + prediction

    public void update(Pose rPose, double velocityX, double velocityY) {
        update(rPose, velocityX, velocityY, true);
    }

    public void update(Pose rPose, double velocityX, double velocityY, boolean shootOnMove) {

        if (!runUpdate) {
            return;
        }

        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

        double shooterX = robotX + 1.7135 * Math.cos(heading) - (-2.252) * Math.sin(heading);
        double shooterY = robotY + 1.7135 * Math.sin(heading) + (-2.252) * Math.cos(heading);

//        double shooterX = robotX;
//        double shooterY = robotY;

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double compDistance2 = Math.hypot(shooterX, shooterY);
        double clampedTime = timeLut.get(Math.max(timePairs.get(0).getKey() + 0.001d, Math.min(timePairs.get(timePairs.size() - 1).getKey() - 0.001d, compDistance2)));

//        double xDiff = (goalPose.getX() - (velocityX * clampedTime)) - shooterX;
//        double yDiff = (goalPose.getY() - (velocityY * clampedTime)) - shooterY;

        if (!shootOnMove) {
            velocityX = 0;
            velocityY = 0;
        }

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
