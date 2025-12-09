package org.firstinspires.ftc.teamcode.overclock.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.LightSensor;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;

import org.firstinspires.ftc.teamcode.overclock.hardware.AdafruitNeoPixel;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

@TeleOp
public class LEDTest extends LinearOpMode {

    AdafruitNeoPixel pixel;
    ColorSensor sensor2;

    @Override
    public void runOpMode() throws InterruptedException {
        pixel = hardwareMap.get(AdafruitNeoPixel.class, "pixel");
        sensor2 = hardwareMap.get(ColorSensor.class, "sensor2");

//        pixel.clearLeds();
        pixel.initialize(22, 3);
        pixel.clearLeds();

        waitForStart();

        while (opModeIsActive()) {
            pixel.clearLeds();

            // Green segment (LEDs 0-6)
            if (((OpticalDistanceSensor) sensor2).getLightDetected() > 0.05f) {
                Color[] greenColors = new Color[7];
                Arrays.fill(greenColors, Color.GREEN);
                pixel.setLeds(0, greenColors);

                Color[] whiteColors = new Color[7];
                Arrays.fill(whiteColors, Color.WHITE);
                pixel.setLeds(7, whiteColors);

            // Blue segment (LEDs 14-21)
                Color[] blueColors = new Color[8];
                Arrays.fill(blueColors, Color.BLUE);
                pixel.setLeds(14, blueColors);
            }
//
//            // White segment (LEDs 7-13)
//            Color[] whiteColors = new Color[7];
//            Arrays.fill(whiteColors, Color.WHITE);
//            pixel.setLeds(7, whiteColors);
//
//            // Blue segment (LEDs 14-21)
//            Color[] blueColors = new Color[8];
//            Arrays.fill(blueColors, Color.BLUE);
//            pixel.setLeds(14, blueColors);

            pixel.show();
        }
    }
}
