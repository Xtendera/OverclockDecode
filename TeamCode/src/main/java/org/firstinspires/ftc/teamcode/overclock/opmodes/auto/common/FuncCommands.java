package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.ShooterVelocityCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class FuncCommands {
    public static InstantCommand startShooter(Robot robot) {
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
}
