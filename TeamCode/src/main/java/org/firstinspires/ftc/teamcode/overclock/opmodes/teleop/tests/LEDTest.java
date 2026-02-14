package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.LightSensor;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;

import org.firstinspires.ftc.teamcode.overclock.hardware.AdafruitNeoPixel;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

@TeleOp(name = "LED Green Test", group = "Tests")
public class LEDTest extends LinearOpMode {

    AdafruitNeoPixel pixel;

    @Override
    public void runOpMode() throws InterruptedException {
        pixel = hardwareMap.get(AdafruitNeoPixel.class, "pixel");

        pixel.initialize(21, 3);
        pixel.clearLeds();

        waitForStart();

        while (opModeIsActive()) {
            pixel.clearLeds();
            Color[] greenColors = new Color[21];
            Arrays.fill(greenColors, Color.GREEN);
            pixel.setLeds(0, greenColors);

            pixel.show();
            sleep(3000);
        }
    }
}
