package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.other;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.overclock.hardware.AdafruitNeoPixel;
import org.firstinspires.ftc.teamcode.overclock.hardware.Color;

import java.util.Arrays;

@TeleOp(name = "LED Switch Test", group = "Tests")
public class LEDSwitchTest extends LinearOpMode {

    AdafruitNeoPixel pixel;

    @Override
    public void runOpMode() throws InterruptedException {
        pixel = hardwareMap.get(AdafruitNeoPixel.class, "pixel");

        pixel.initialize(20, 3);
        pixel.clearLeds();

        waitForStart();

        boolean prev = false;

        Color[] color = new Color[20];
        Arrays.fill(color, Color.GREEN);
        pixel.clearLeds();
        pixel.setLeds(0, color);

        pixel.show();

        while (opModeIsActive()) {
            if (gamepad1.a && !prev) {
                if (color[0] == Color.GREEN) {
                    Arrays.fill(color, Color.PURPLE);

                } else {
                    Arrays.fill(color, Color.GREEN);

                }
                pixel.clearLeds();
                pixel.setLeds(0, color);
                pixel.show();
            }
            prev = gamepad1.a;
            sleep(25);
        }
    }
}
