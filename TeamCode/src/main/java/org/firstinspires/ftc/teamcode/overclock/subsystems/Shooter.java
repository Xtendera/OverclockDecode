package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

import java.util.Arrays;

public class Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private final PIDFController controller = new PIDFController(MConstants.SHOOTER_COEFF);
    private final InterpLUT velocityLut = new InterpLUT();
    private final InterpLUT hoodLut = new InterpLUT();

    public Shooter() {
        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);
        velocityLut.add(robot.drive.dunk.distanceFrom(goalPose), MConstants.DUNK_SHOOTER_TPS);
        velocityLut.add(robot.drive.corner.distanceFrom(goalPose), MConstants.CORNER_SHOOTER_TPS);
        velocityLut.add(robot.drive.jumper.distanceFrom(goalPose), MConstants.JUMPER_SHOOTER_TPS);
        velocityLut.add(robot.drive.s3.distanceFrom(goalPose), MConstants.S3_SHOOTER_TPS);
        velocityLut.add(robot.drive.midtown.distanceFrom(goalPose), MConstants.MIDTOWN_SHOOTER_TPS);
        velocityLut.add(robot.drive.downtown.distanceFrom(goalPose), MConstants.DOWNTOWN_SHOOTER_TPS);
        velocityLut.createLUT();

        hoodLut.add(robot.drive.dunk.distanceFrom(goalPose), MConstants.DUNK_HOOD);
        hoodLut.add(robot.drive.jumper.distanceFrom(goalPose), MConstants.JUMPER_HOOD);
        hoodLut.add(robot.drive.s3.distanceFrom(goalPose), MConstants.S3_HOOD);
        hoodLut.createLUT();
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

    public void update(Pose rPose) {
        double robotX = rPose.getX();      // inch
        double robotY = rPose.getY();      // inch
        double heading = rPose.getHeading(); // rad


        double xDiff = robot.fromRed(MConstants.GOAL_POS).getX() - robotX;
        double yDiff = robot.fromRed(MConstants.GOAL_POS).getY() - robotY;
//        double hypot = Math.hypot(xDiff, yDiff);
        double angleToTarget = Math.atan2(yDiff,xDiff); // rad
        double turretError = angleToTarget - heading;
        while (turretError > (Math.PI + 0.25 * Math.PI)) turretError -= 2 * Math.PI;
        while (turretError < (-Math.PI - 0.25 * Math.PI)) turretError += 2 * Math.PI;

        robot.turretMotor.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
        robot.turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.turretMotor.setPower(1.0f);

        Pose goalPose = robot.fromRed(MConstants.GOAL_POS);

        double distance = rPose.distanceFrom(goalPose);

        double velocityMinDistance = robot.drive.dunk.distanceFrom(goalPose);
        double velocityMaxDistance = robot.drive.downtown.distanceFrom(goalPose);
        double clampedVelocityDistance = Math.max(velocityMinDistance + 0.00001d, Math.min(distance, velocityMaxDistance - 0.00001d));

        double hoodMinDistance = robot.drive.dunk.distanceFrom(goalPose);
        double hoodMaxDistance = robot.drive.s3.distanceFrom(goalPose);
        double clampedHoodDistance = Math.max(hoodMinDistance + 0.00001d, Math.min(distance, hoodMaxDistance - 0.00001d));

        controller.setSetPoint(velocityLut.get(clampedVelocityDistance));
        robot.shooterMotor.set(controller.calculate(getCurrVel()));
        robot.hoodServo.set(hoodLut.get(clampedHoodDistance));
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
        robot.flipperServo.set(pos);
    }
    public Double getFlipper() {
        return robot.flipperServo.get();
    }
}
