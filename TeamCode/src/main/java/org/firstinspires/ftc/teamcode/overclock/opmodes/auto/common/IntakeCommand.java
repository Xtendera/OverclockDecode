package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.overclock.commands.RunIntakeCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class IntakeCommand extends SequentialCommandGroup {
    public IntakeCommand(Intake intake, Shooter shooter) {
        addCommands(
                new InstantCommand(() -> intake.forceIntakePower(MConstants.INTAKE_POWER)),
                new RunIntakeCommand(intake, shooter).withTimeout(2500),
//                new WaitCommand(1000),
                new InstantCommand(intake::stopIntake)
        );
        addRequirements(intake, shooter);
    }
}
