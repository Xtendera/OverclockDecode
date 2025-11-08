package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Shooter extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private long currVel = 0;

    public void setShooterVel(long shooterTPS) {
        currVel = shooterTPS;
        robot.shooterMotor.motorEx.setVelocity(Math.min(Math.max(shooterTPS, 0), MConstants.MAX_SHOOTER_TPS));
//        robot.shooterMotor.motorEx.setVelocity(1500);
//        robot.shooterMotor.set(1.0f);
    }

    public long getCurrVel() {
        return currVel;
    }
    public void setPower(Double power) {
//        robot.shooterMotor.setRunMode(Motor.RunMode.RawPower);
        robot.shooterMotor.set(power);
    }

    public void toggleShooter() {
        toggleShooter(currVel);
    }

    public void toggleShooter(long shooterTPS) {
        if (currVel != shooterTPS) {
            setShooterVel(shooterTPS);
        } else {
            robot.shooterMotor.stopMotor();
            currVel = 0;
        }
    }

    public void setFlipper(Double pos) {
        robot.flipperServo.set(pos);
    }
}
