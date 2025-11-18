package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private final PIDFController controller = new PIDFController(MConstants.SHOOTER_COEFF);

    public void setShooterVel(double shooterTPS) {
//        robot.shooterMotor.motorEx.setVelocity(Math.min(Math.max(shooterTPS, 0), MConstants.MAX_SHOOTER_TPS));
//        robot.shooterMotor.setVelocity(Math.min(Math.max(shooterTPS, 0), MConstants.MAX_SHOOTER_TPS));
//        robot.shooterMotor.set(1.0f);
        controller.setSetPoint(shooterTPS);
        robot.shooterMotor.set(
                controller.calculate(getCurrVel())
        );

    }

    public void update() {
//        setShooterVel(currVel);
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
