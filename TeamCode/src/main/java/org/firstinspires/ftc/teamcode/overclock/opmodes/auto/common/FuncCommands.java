package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.ShooterVelocityCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class FuncCommands {

    public static InstantCommand startShooter(Robot robot) {
        return startShooter(robot, MConstants.KICKER_POWER);
    }

    public static InstantCommand startShooter(Robot robot, double speed) {
        return new InstantCommand(() -> {
            robot.shooter.setKicker(MConstants.KICKER_POWER);
            robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
        });
    }

    public static InstantCommand openGate(Robot robot) {
        return new InstantCommand(() -> {
            robot.shooter.setGate(MConstants.GATE_OPEN);
        });
    }

    public static InstantCommand stopShooter(Robot robot) {
        return new InstantCommand(() -> {
            robot.shooter.setGate(MConstants.GATE_CLOSE);
            robot.shooter.setKicker(0.0d);
            robot.intake.forceIntakePower(0.0d);
        });
    }

    public static InstantCommand closeGate(Robot robot) {
        return new InstantCommand(() -> {
            robot.shooter.setGate(MConstants.GATE_CLOSE);
        });
    }

    public static SequentialCommandGroup shootThreeRapid(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                startShooter(robot),
                new ShooterVelocityCommand(robot.shooter),
                new WaitCommand(350),
                openGate(robot),
                new WaitCommand(1000),
                stopShooter(robot),
                closeGate(robot)
                );
    }

    public static SequentialCommandGroup shootThreeRapidStart(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                new ShooterVelocityCommand(robot.shooter),
                startShooter(robot),
                new WaitCommand(350),
                openGate(robot),
                new WaitCommand(850),
                stopShooter(robot),
                closeGate(robot)
        );
    }

    public static SequentialCommandGroup shootThreeFar(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                startShooter(robot, MConstants.FAR_KICKER_POWER),
                new ShooterVelocityCommand(robot.shooter),
                new WaitCommand(350),
                // Shoot 1
                openGate(robot),
                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 60).withTimeout(200),
                closeGate(robot),
                // Shoot 2
                openGate(robot),
                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 60).withTimeout(200),
                closeGate(robot),
                // Shoot 3
                openGate(robot),
                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 60).withTimeout(200),
                closeGate(robot),
                stopShooter(robot)
            );
    }
}
