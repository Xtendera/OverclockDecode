package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

public class Pixel extends SubsystemBase {
    private final Robot robot = Robot.getInstance();
    public void update() {
        Color pixelColor = Color.WHITE;
        if (robot.detector.isInLaunchZone()) {
            pixelColor = Color.PURPLE;
        }
        robot.pixelController.clearLeds();
        if (robot.intake.isSense3() && robot.intake.isSense2() && robot.intake.isSense1()) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(0, greenColors);
        }

        if (robot.intake.isSense3() && robot.intake.isSense2()) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(7, greenColors);
        }

        if (robot.intake.isSense3()) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(14, greenColors);
        }

        robot.pixelController.show();
    }
}
