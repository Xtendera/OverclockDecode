package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.RepeatCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.ShooterVelocityCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.globals.Util;

public class FuncCommands {

    public static InstantCommand startIntakeKicker(Robot robot) {
        return startIntakeKicker(robot, MConstants.KICKER_POWER);
    }

    public static InstantCommand startIntakeKicker(Robot robot, double speed) {
        return new InstantCommand(() -> {
            robot.shooter.setKicker(MConstants.KICKER_POWER);
            robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
        });
    }

    public static InstantCommand setKicker(Robot robot, double speed) {
        return new InstantCommand(() -> robot.shooter.setKicker(speed));
    }

    public static InstantCommand setIntake(Robot robot, double speed) {
        return new InstantCommand(() -> robot.intake.forceIntakePower(speed));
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

    // Does not perform some checks that shootThreeRapid does
    public static SequentialCommandGroup shootThreeRapidU(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
//                                startIntakeKicker(robot),
//                                new WaitCommand(150),
//                                stopShooter(robot)
                startIntakeKicker(robot),
                openGate(robot),
                new WaitCommand(750),
                stopShooter(robot),
                closeGate(robot)
        );
    }

    public static SequentialCommandGroup shootThreeRapidFarU(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
//                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 3.0f),
                startIntakeKicker(robot),
                openGate(robot),
                new WaitCommand(750),
                stopShooter(robot),
                closeGate(robot)
        );
    }

    public static SequentialCommandGroup shootThreeRapid(Follower follower, Robot robot) {
        return new SequentialCommandGroup( //startIntakeKicker
                new ShooterVelocityCommand(robot.shooter),
//                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 2.5f),
                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.shooter.getTurretTargetPos(), 8)),
                startIntakeKicker(robot),
                openGate(robot),
                new WaitCommand(750),
                stopShooter(robot),
                closeGate(robot)
                );
    }

    public static SequentialCommandGroup shootThreeRapidStart(Follower follower, Robot robot) {
        return new SequentialCommandGroup( //startIntakeKicker
                new ParallelCommandGroup(
                        new ShooterVelocityCommand(robot.shooter),
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.forceIntakePower(1.0d)),
                                new WaitCommand(1500),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
//                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 2.5f),
                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.shooter.getTurretTargetPos(), 8)),
                startIntakeKicker(robot),
                openGate(robot),
                new WaitCommand(1000),
                stopShooter(robot),
                closeGate(robot)
        );
    }
}
