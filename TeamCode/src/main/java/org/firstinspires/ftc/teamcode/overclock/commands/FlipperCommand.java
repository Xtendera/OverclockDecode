package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class FlipperCommand extends CommandBase {
    private final Intake intake;
    private final Shooter shooter;

    private final Double position;

    public FlipperCommand(Intake intake, Shooter shooter, Double position) {
        this.intake = intake;
        this.shooter = shooter;
        this.position = position;
        addRequirements(intake);
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
            intake.stopIntake();
            shooter.setFlipper(position);
    }
}
