package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

public class Pixel extends SubsystemBase {
    private final Robot robot = Robot.getInstance();
    public void update() {
        robot.pixelController.clearLeds();
        boolean ballInShooter = robot.intake.isSense3() || robot.shooter.getFlipper() == MConstants.FLIPPER_HOLD;
        if (ballInShooter && robot.intake.isSense2() && robot.intake.isSense1()) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, Color.WHITE);
            robot.pixelController.setLeds(0, greenColors);
        }

        if (ballInShooter && robot.intake.isSense2()) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, Color.WHITE);
            robot.pixelController.setLeds(7, greenColors);
        }

        if (ballInShooter) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, Color.WHITE);
            robot.pixelController.setLeds(14, greenColors);
        }

        robot.pixelController.show();
    }
}
