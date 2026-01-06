package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private final PIDFController controller = new PIDFController(MConstants.SHOOTER_COEFF);
    private final InterpLUT velocityLut = new InterpLUT();
    private final InterpLUT hoodLut = new InterpLUT();

    public boolean isHolding = false;
    public boolean tracking = true;

    public int currTurretTarget = 0;

    public Shooter() {
//        velocityLut.add(robot.drive.dunk.distanceFrom(goalPose), MConstants.DUNK_SHOOTER_TPS);
//        velocityLut.add(robot.drive.corner.distanceFrom(goalPose), MConstants.CORNER_SHOOTER_TPS);
//        velocityLut.add(robot.drive.freeThrow.distanceFrom(goalPose), MConstants.FREE_THROW_SHOOTER_TPS);
//        velocityLut.add(robot.drive.jumper.distanceFrom(goalPose), MConstants.JUMPER_SHOOTER_TPS);
//        velocityLut.add(robot.drive.s3.distanceFrom(goalPose), MConstants.S3_SHOOTER_TPS);
//        velocityLut.add(robot.drive.midtown.distanceFrom(goalPose), MConstants.MIDTOWN_SHOOTER_TPS);
//        velocityLut.add(robot.drive.downtown.distanceFrom(goalPose), MConstants.DOWNTOWN_SHOOTER_TPS);
        velocityLut.add(40.21187f, 994.93333f);
        velocityLut.add(64.9327f, 1066.9333f);
        velocityLut.add(90.34973f, 1214.0156f);
        velocityLut.add(99.0683f, 1241.0156f);
        velocityLut.add(124.9044f, 1371.9215f);
        velocityLut.add(139.5629f, 1458.5725f);
        velocityLut.add(159.5383f, 1544.988f);
        velocityLut.createLUT();

//        hoodLut.add(robot.drive.dunk.distanceFrom(goalPose), MConstants.DUNK_HOOD);
//        hoodLut.add(robot.drive.jumper.distanceFrom(goalPose), MConstants.JUMPER_HOOD);
//        hoodLut.add(robot.drive.s3.distanceFrom(goalPose), MConstants.S3_HOOD);
        hoodLut.add(40.21187f, 0.365f);
        hoodLut.add(64.9327f, 0.42111f);
        hoodLut.add(90.34973f, 0.430555f);
        hoodLut.add(99.0683f, 0.45555f);
        hoodLut.add(124.9044f, 0.5f);
        hoodLut.add(139.5629f, 0.5f);
        hoodLut.add(159.5383f, 0.5f);
        hoodLut.createLUT();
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
        controller.setSetPoint(shooterTPS);
        if (shooterTPS == 0) {
            robot.shooterMotor.stopMotor();
            return;
        }
        robot.shooterMotor.set(
                controller.calculate(getCurrVel())
        );

    }

    private double ballSpeed(double flywheelTPS) {
        double rpm = MConstants.toRPM(flywheelTPS);

        double circumference = 2.0 * Math.PI * MConstants.FLYWHEEL_RADIUS;

        double linearSpeed = (rpm * circumference) / 60; // inches/sec

        return linearSpeed * MConstants.FLYWHEEL_FF;
    }

    public void update(Pose rPose, double velocityX, double velocityY) {
        double robotX = rPose.getX();
        double robotY = rPose.getY();
        double heading = rPose.getHeading();

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double xDiff = goalPose.getX() - robotX;
        double yDiff = goalPose.getY() - robotY;
        double initialDistance = Math.hypot(xDiff, yDiff);

        // Iterative compensation
        double compDistance = initialDistance;
        double compGoalX;
        double compGoalY;

        for (int i = 0; i < 3; i++) {
            double clampedDist = Math.max(40.21187f + 0.001d, Math.min(compDistance, 159.5383f - 0.001d));
            double targetTPS = velocityLut.get(clampedDist);
            double estimatedBallSpeed = ballSpeed(targetTPS);
            double flightTime = compDistance / estimatedBallSpeed;

            compGoalX = goalPose.getX() - (velocityX * flightTime);
            compGoalY = goalPose.getY() - (velocityY * flightTime);

            xDiff = compGoalX - robotX;
            yDiff = compGoalY - robotY;
            compDistance = Math.hypot(xDiff, yDiff);
        }

        double angleToTarget = Math.atan2(yDiff, xDiff);
        double turretError = angleToTarget - heading;
        turretError = Math.atan2(Math.sin(turretError), Math.cos(turretError));

        if (tracking) {
            robot.turretMotor.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
            currTurretTarget = (int) (turretError * MConstants.TURRET_KP);
        } else {
            robot.turretMotor.setTargetPosition(0);
            currTurretTarget = 0;
        }

        robot.turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.turretMotor.setPower(1.0f);

        double clampedDistance = Math.max(40.21187f + 0.001d, Math.min(compDistance, 159.5383f - 0.001d));

        controller.setSetPoint(velocityLut.get(clampedDistance));
        robot.shooterMotor.set(controller.calculate(getCurrVel()));
        robot.hoodServo.set(hoodLut.get(clampedDistance));

        if (robot.flipperServo.get() != MConstants.FLIPPER_UP) {
            robot.shooter.flipperIdle();
        }
    }

    public double getTargetVel() {
        return controller.getSetPoint();
    }

    public double getCurrVel() {
        return robot.shooterMotor.getCorrectedVelocity();
    }
    public void setPower(Double power) {
//        robot.shooterMotor.setRunMode(Motor.RunMode.RawPower);
        robot.shooterMotor.set(power);
    }

    public void toggleShooter() {
        toggleShooter(controller.getSetPoint());
    }

    public void toggleShooter(double shooterTPS) {
        if (controller.getSetPoint() != shooterTPS) {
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
