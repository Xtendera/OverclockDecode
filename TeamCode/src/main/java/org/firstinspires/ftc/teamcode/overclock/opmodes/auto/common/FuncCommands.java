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

//    public static SequentialCommandGroup shootThreeFar(Follower follower, Robot robot) {
//        return new SequentialCommandGroup(
//                new ShooterVelocityCommand(robot.shooter),
//                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 4.5f),
//                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.motorEx.getTargetPosition(), 6)),
//                startShooter(robot, MConstants.FAR_KICKER_POWER),
//                new WaitCommand(500),
//                // Shoot 1
//                openGate(robot),
//                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 30).withTimeout(300),
//                closeGate(robot),
//                new ParallelCommandGroup(
//                        new ShooterVelocityCommand(robot.shooter),
//                        new WaitCommand(500)
//                ),
//                // Shoot 2
//                openGate(robot),
//                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 30).withTimeout(300),
//                closeGate(robot),
//                new ParallelCommandGroup(
//                        new ShooterVelocityCommand(robot.shooter),
//                        new WaitCommand(500)
//                ),
//                // Shoot 3
//                openGate(robot),
//                new WaitUntilCommand(() -> robot.shooter.getCurrVel() < robot.shooter.targetShooterVelocity - 30).withTimeout(300),
//                closeGate(robot),
//                stopShooter(robot)
//        );
//    }

    public static SequentialCommandGroup shootThreeFar(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                new ShooterVelocityCommand(robot.shooter),
                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 4.5f),
                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.motorEx.getTargetPosition(), 6)),
                startIntakeKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(400),
                // Shoot 1
                openGate(robot),
                new WaitCommand(200),
                closeGate(robot),
                stopShooter(robot),
                new WaitCommand(300),
                // Shoot 2
                new ShooterVelocityCommand(robot.shooter),
                openGate(robot),
                startIntakeKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(200),
                closeGate(robot),
                new WaitCommand(300),
                // Shoot 3
                new ShooterVelocityCommand(robot.shooter),
                openGate(robot),
                startIntakeKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(200),
                closeGate(robot),
                new WaitCommand(300),
                // Shoot 4
                new ShooterVelocityCommand(robot.shooter),
                openGate(robot),
                startIntakeKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(400),
                closeGate(robot),
                new WaitCommand(300)
                );
    }

    public static SequentialCommandGroup shootThreeFarDual(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                new ShooterVelocityCommand(robot.shooter),
                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 4.5f),
                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.motorEx.getTargetPosition(), 6)),
                setIntake(robot, MConstants.FAR_INTAKE_POWER),
                new WaitCommand(400),
                setIntake(robot, 0.0f),
                // Shoot 1
                openGate(robot),
                setKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(200),
                closeGate(robot),
                setKicker(robot, 0.0f),

                // Shoot 2
                new ShooterVelocityCommand(robot.shooter),
                setIntake(robot, MConstants.FAR_INTAKE_POWER),
                new WaitCommand(400),
                setIntake(robot, 0.0f),
                openGate(robot),
                setKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(200),
                closeGate(robot),
                setKicker(robot, 0.0f),

                // Shoot 3
                new ShooterVelocityCommand(robot.shooter),
                setIntake(robot, MConstants.FAR_INTAKE_POWER),
                new WaitCommand(400),
                setIntake(robot, 0.0f),
                openGate(robot),
                setKicker(robot, MConstants.FAR_KICKER_POWER),
                new WaitCommand(200),
                closeGate(robot),
                setKicker(robot, 0.0f)
        );
    }

    public static SequentialCommandGroup shootSomeFar(Follower follower, Robot robot) {
        return new SequentialCommandGroup(
                new ShooterVelocityCommand(robot.shooter),
                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 4.5f),
                new WaitUntilCommand(() -> Util.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.motorEx.getTargetPosition(), 6)),
//                startShooter(robot, MConstants.FAR_KICKER_POWER),
//                new WaitCommand(400),
                new RepeatCommand(new InstantCommand(() -> {
                    if (Util.thres(robot.shooter.getCurrVel(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                        robot.shooter.setGate(MConstants.GATE_OPEN);
                        robot.shooter.setKicker(MConstants.FAR_KICKER_POWER);
                        robot.intake.forceIntakePower(MConstants.FAR_INTAKE_POWER);
                    } else {
                        robot.shooter.setGate(MConstants.GATE_CLOSE);
                        robot.shooter.setKicker(0.0d);
                        robot.intake.forceIntakePower(MConstants.FAR_INTAKE_POWER);
                    }
                })).withTimeout(5000)
        );
    }
}
