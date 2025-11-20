package org.firstinspires.ftc.teamcode.overclock.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Util;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class ShooterVelocityCommand extends CommandBase {
    private final Shooter shooter;
    private final double shooterVelocity;

    @Override
    public void initialize() {
        shooter.setShooterVel(shooterVelocity);
    }

    @Override
    public boolean isFinished() {
        return Util.thres(shooter.getCurrVel(), shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD);
    }

    public ShooterVelocityCommand(Shooter shooter, double shooterVelocity) {
        this.shooter = shooter;
        this.shooterVelocity = shooterVelocity;
        addRequirements(shooter);
    }
}
