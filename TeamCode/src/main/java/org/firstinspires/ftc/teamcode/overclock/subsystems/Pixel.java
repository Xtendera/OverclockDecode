package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

public class Pixel extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    boolean prev1, prev2, prev3, prevLaunch = false;

    public boolean sortMode = false;
    public boolean isGreen = false;

    public void setColorAlliance() {
        Color pixelColor = Color.PINK;
        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.BLUE) {
            pixelColor = Color.BLUE;
        }

        Color[] colors = new Color[20];
        Arrays.fill(colors, pixelColor);
        robot.pixelController.setLeds(0, colors);
        robot.pixelController.show();
    }

    public void update() {

        if (sortMode) {
            robot.pixelController.clearLeds();

            Color[] selectedColor = new Color[13];

            if (isGreen) {
                Arrays.fill(selectedColor, Color.GREEN);
            } else {
                Arrays.fill(selectedColor, Color.PURPLE);
            }

            Color[] sensorColor = new Color[7];
            if (robot.intake.getSense3()[2] <= ((robot.intake.getSense3()[1] + robot.intake.getSense3()[3]) / 2)) {
                Arrays.fill(sensorColor, Color.PURPLE);
            } else {
                Arrays.fill(sensorColor, Color.GREEN);
            }

            robot.pixelController.setLeds(0, sensorColor);
            robot.pixelController.setLeds(7, selectedColor);
            robot.pixelController.show();
            return;
        }

        if (prev1 == robot.intake.isSense1() && prev2 != robot.intake.isSense2() && prev3 != robot.intake.isSense3() && prevLaunch == robot.detector.isInLaunchZone()) {
            return;
        }

        boolean sense1 = robot.intake.isSense1();
        boolean sense2 = robot.intake.isSense2();
        boolean sense3 = robot.intake.isSense3();

        int prevColorCounter = 0;
        if (prev1) prevColorCounter++;
        if (prev2) prevColorCounter++;
        if (prev3) prevColorCounter++;

        int colorCounter = 0;
        if (sense1) colorCounter++;
        if (sense2) colorCounter++;
        if (sense3) colorCounter++;

        if (colorCounter < prevColorCounter && !MConstants.resetCache && MConstants.OP_MODE_TYPE == MConstants.OpModeType.TELEOP) {
            sense1 = prev1;
            sense2 = prev2;
            sense3 = prev3;
        } else {
            MConstants.resetCache = false;
        }

        Color pixelColor = Color.WHITE;
        if (robot.detector.isInLaunchZone()) {
            pixelColor = Color.PURPLE;
        }
        robot.pixelController.clearLeds();
        if (sense3 && sense2 && sense1) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(0, greenColors);
        }

        if (sense3 && sense2) {
            Color[] greenColors = new Color[7];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(7, greenColors);
        }

        if (sense3) {
            Color[] greenColors = new Color[6];
            Arrays.fill(greenColors, pixelColor);
            robot.pixelController.setLeds(14, greenColors);
        }

        robot.pixelController.show();

        prev1 = sense1;
        prev2 = sense2;
        prev3 = sense3;
        prevLaunch = robot.detector.isInLaunchZone();
    }
}
