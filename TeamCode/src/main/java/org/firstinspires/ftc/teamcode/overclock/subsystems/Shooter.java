package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.pedropathing.geometry.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

import java.util.Arrays;

public class Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private final PIDFController controller = new PIDFController(MConstants.SHOOTER_COEFF);
    private final InterpLUT lut = new InterpLUT();

    public Shooter() {
        lut.add(robot.drive.dunk.distanceFrom(MConstants.GOAL_POS), MConstants.DUNK_SHOOTER_TPS);
        lut.add(robot.drive.jumper.distanceFrom(MConstants.GOAL_POS), MConstants.JUMPER_SHOOTER_TPS);
        lut.add(robot.drive.corner.distanceFrom(MConstants.GOAL_POS), MConstants.CORNER_SHOOTER_TPS);
        lut.add(robot.drive.s3.distanceFrom(MConstants.GOAL_POS), MConstants.S3_SHOOTER_TPS);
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
//        setShooterVel(currVel);
        if (controller.getSetPoint() == 0) {
            return;
        }
        controller.setSetPoint(lut.get(rPose.distanceFrom(MConstants.GOAL_POS)));
        robot.shooterMotor.set(
                controller.calculate(getCurrVel())
        );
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
}
