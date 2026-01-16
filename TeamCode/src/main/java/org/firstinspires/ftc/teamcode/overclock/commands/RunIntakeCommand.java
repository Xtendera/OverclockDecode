package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class RunIntakeCommand extends CommandBase {
    Intake intake;
    Shooter shooter;
    public RunIntakeCommand(Intake intake, Shooter shooter) {
        this.intake = intake;
        this.shooter = shooter;
        addRequirements(intake);
    }

    @Override
    public boolean isFinished() {
        return shooter.getFlipper() == MConstants.FLIPPER_HOLD;
    }
}
