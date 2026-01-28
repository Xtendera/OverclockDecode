package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.ShooterVelocityCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.Util;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class ShootThreeCommand extends SequentialCommandGroup {

    public ShootThreeCommand(Follower follower, Shooter shooter, Intake intake) {
        addCommands(
                new IntakeCommand(intake, shooter),
                new WaitUntilCommand(() -> Math.abs(follower.getVelocity().getMagnitude()) <= 4.0f),
                new WaitUntilCommand(() -> Util.thres(shooter.getTurretPos(), shooter.getTurretTargetPos(), 20)),
                new ShooterVelocityCommand(shooter),
                new ShootCommand(shooter),
                new IntakeCommand(intake, shooter),
                new ShooterVelocityCommand(shooter),
                new ShootCommand(shooter),
                new IntakeCommand(intake, shooter),
                new ShooterVelocityCommand(shooter),
                new ShootCommand(shooter)
        );
        addRequirements(shooter);
    }
}
