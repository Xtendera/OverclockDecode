package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class ShootCommand extends CommandBase {
    private final Shooter shooter;

    public ShootCommand(Shooter shooter) {
        this.shooter = shooter;
    }

    @Override
    public void execute() {
//        if (shooter.getFlipper() != MConstants.FLIPPER_UP) {
//            shooter.setFlipper(MConstants.FLIPPER_UP);
//        }
    }

    @Override
    public void end(boolean interrupted) {
//        shooter.setFlipper(MConstants.FLIPPER_DOWN);
    }
}
