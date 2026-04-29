package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class ShootCommand extends SequentialCommandGroup {
    public ShootCommand(Shooter shooter) {
//        addCommands(
//                new InstantCommand(shooter::setInitialCurrent),
//                new InstantCommand(() ->
//                        shooter.setFlipper(MConstants.FLIPPER_UP)),
//                new ParallelRaceGroup(
//                        new WaitCommand(300),
//                        new VelocityCurrentCommand(shooter)
//                ),
//                new InstantCommand(() -> shooter.setFlipper(MConstants.FLIPPER_DOWN))
//        );
        addRequirements(shooter);
    }
}
