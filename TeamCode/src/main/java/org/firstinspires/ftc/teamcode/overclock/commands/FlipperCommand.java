package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class FlipperCommand extends CommandBase {
    private Robot robot;

    public FlipperCommand() {
        robot = Robot.getInstance();
    }

    @Override
    public void initialize() {
//        if (Math.abs(robot.shooterMotor.getVelocity() - MConstants.MAX_SHOOTER_TPS) <= MConstants.SHOOTER_TPS_THRESHOLD) {
            robot.intake.stopIntake();
            robot.shooter.setFlipper(MConstants.FLIPPER_UP);
//        }
    }
}
