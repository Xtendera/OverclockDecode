package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class VelocityCurrentCommand extends CommandBase {
    Shooter shooter;
    public VelocityCurrentCommand(Shooter shooter) {
        this.shooter = shooter;
    }

    @Override
    public boolean isFinished() {
        return shooter.getCurrent() - shooter.getInitialCurrent() > 500;
    }
}
