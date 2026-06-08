package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class ShooterVelocityCommand extends CommandBase {
    private final Shooter shooter;

    public ShooterVelocityCommand(Shooter shooter) {
        this.shooter = shooter;
        addRequirements(shooter);
    }

    @Override
    public boolean isFinished() {
        return Robot.getInstance().thres(shooter.getCurrVel(), shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD);
    }
}
