package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class IntakeThreeCommand extends CommandBase {
    Intake intake;
    Shooter shooter;

    public IntakeThreeCommand(Intake intake, Shooter shooter) {
        this.intake = intake;
        this.shooter = shooter;
    }

    @Override
    public boolean isFinished() {
        boolean ballInShooter = intake.isSense3() || shooter.isHolding;
        return ballInShooter && intake.isSense2() && intake.isSense1();
    }
}
