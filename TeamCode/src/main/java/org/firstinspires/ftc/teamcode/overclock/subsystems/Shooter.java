package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class
Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private final PIDFController shooterController = new PIDFController(MConstants.SHOOTER_COEFF);
    public final PIDFController turretController = new PIDFController(MConstants.TURRET_COEFF);

    private final InterpLUT velocityLut = new InterpLUT();
    private final InterpLUT hoodLut = new InterpLUT();

    public boolean isHolding = false;
    public boolean tracking = true;
    public double newGoalX = 0;
    public double newGoalY = 0;

    public int currTurretTarget = 0;

    public Shooter() {
//        velocityLut.add(40.21187f, 994.93333f * 1.35);
//        velocityLut.add(64.9327f, 1380.9333f);
//        velocityLut.add(90.34973f, 1700);
//        velocityLut.add(99.0683f, 1750);
//        velocityLut.add(124.9044f, 1880);
//        velocityLut.add(139.5629f, 1916);
//        velocityLut.add(159.5383f, 2000);
//        velocityLut.createLUT();

        velocityLut.add(40.21187f, 994.93333f);
        velocityLut.add(64.9327f, 1066.9333f);
        velocityLut.add(90.34973f, 1214.0156f);
        velocityLut.add(99.0683f, 1241.0156f);
        velocityLut.add(124.9044f, 1371.9215f);
        velocityLut.add(139.5629f, 1458.5725f);
        velocityLut.add(159.5383f, 1544.988f);
        velocityLut.createLUT();

//        hoodLut.add(40.21187f, 0.3f);
//        hoodLut.add(64.9327f, 0.34f);
//        hoodLut.add(90.34973f, 0.37f);
//        hoodLut.add(99.0683f, 0.38f);
//        hoodLut.add(124.9044f, 0.385f);
//        hoodLut.add(139.5629f, 0.406f);
//        hoodLut.add(159.5383f, 0.406f);
//        hoodLut.createLUT();
        hoodLut.add(40.21187f, 0.3f);
        hoodLut.add(64.9327f, 0.34f);
        hoodLut.add(90.34973f, 0.37f);
        hoodLut.add(99.0683f, 0.38f);
        hoodLut.add(124.9044f, 0.385f);
        hoodLut.add(139.5629f, 0.406f);
        hoodLut.add(159.5383f, 0.406f);
        hoodLut.createLUT();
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
        shooterController.setSetPoint(shooterTPS);
        if (shooterTPS == 0) {
            robot.shooterMotor.stopMotor();
            return;
        }
        robot.shooterMotor.set(
                shooterController.calculate(getCurrVel())
        );

    }

    public void updateTurret(Pose rPose, double velocityX, double velocityY) {
        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

        double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
        double shooterY = robotY - (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));

//        double shooterX = robotX;
//        double shooterY = robotY;

        updateTurret(rPose, velocityX, velocityY, shooterX, shooterY);
    }

    private void updateTurret(Pose rPose, double velocityX, double velocityY, double shooterX, double shooterY) {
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

        turretController.setCoefficients(MConstants.TURRET_COEFF);

        if (tracking) {
//            turretController.setSetPoint((int) (turretError * MConstants.TURRET_KP));
            robot.turretMotor.motorEx.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
        } else {
            robot.turretMotor.motorEx.setTargetPosition(0);
//            turretController.setSetPoint(0);
        }

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.turretMotor.motorEx.setPower(1.0f);

        currTurretTarget = (int) turretController.getSetPoint();

        robot.turretMotor.set(turretController.calculate(robot.turretMotor.getCurrentPosition()));
    }

    private double getShooterPower() {
        return (MConstants.SHOOTER_KV * getTargetVel()) + (MConstants.SHOOTER_COEFF.p * (getTargetVel() - getCurrVel())) + MConstants.SHOOTER_KS;
    }

    public void updateShooterPower() {
        shooterController.setCoefficients(MConstants.SHOOTER_COEFF);
//        robot.shooterMotor.set(shooterController.calculate(getCurrVel()));
        robot.shooterMotor.set(getShooterPower());
    }

    boolean runUpdate = true;

    public void update(Pose rPose, double velocityX, double velocityY) {

        if (!runUpdate) {
            return;
        }

        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

        double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
        double shooterY = robotY - (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));

//        double shooterX = robotX;
//        double shooterY = robotY;

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double xDiff = (goalPose.getX() - (velocityX * MConstants.FLYWHEEL_FF)) - shooterX;
        double yDiff = (goalPose.getY() - (velocityY * MConstants.FLYWHEEL_FF)) - shooterY;
        double compDistance = Math.hypot(xDiff, yDiff);

        updateTurret(rPose, velocityX, velocityY, shooterX, shooterY);

        double clampedDistance = Math.max(40.21187f + 0.001d, Math.min(compDistance, 159.5383f - 0.001d));

        shooterController.setSetPoint(velocityLut.get(clampedDistance));
//        robot.shooterMotor.set(shooterController.calculate(getCurrVel()));
        updateShooterPower();
        robot.hoodServo.set(hoodLut.get(clampedDistance));

        if (robot.flipperServo.get() != MConstants.FLIPPER_UP) {
            robot.shooter.flipperIdle();
        }
    }

    public double getTargetVel() {
        return shooterController.getSetPoint();
    }

    public double getCurrVel() {
        return robot.shooterMotor.getCorrectedVelocity();
    }
    public void setPower(Double power) {
//        robot.shooterMotor.setRunMode(Motor.RunMode.RawPower);
        robot.shooterMotor.set(power);
    }

    public void toggleShooter() {
        toggleShooter(shooterController.getSetPoint());
    }

    public void toggleShooter(double shooterTPS) {
        if (shooterController.getSetPoint() != shooterTPS) {
            setShooterVel(shooterTPS);
        } else {
            setShooterVel(MConstants.IDLE_SHOOTER_TPS);
        }
    }

    public void setFlipper(Double pos) {
        isHolding = false;
        robot.flipperServo.set(pos);
    }
    public void flipperShoot() {
        isHolding = false;
        robot.flipperServo.set(MConstants.FLIPPER_UP);
    }

    public void flipperIdle() {
        if (robot.intake.isSense3()) {
            isHolding = true;
            robot.flipperServo.set(MConstants.FLIPPER_HOLD);
        } else if (!isHolding) {
            robot.flipperServo.set(MConstants.FLIPPER_DOWN);
        }
    }

    public Double getFlipper() {
        return robot.flipperServo.get();
    }
}
