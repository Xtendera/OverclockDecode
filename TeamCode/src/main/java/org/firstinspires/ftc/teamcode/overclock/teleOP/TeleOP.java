package org.firstinspires.ftc.teamcode.overclock.teleOP;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name="TeleOP", group = "AAA")
public class TeleOP extends OpMode {
    private Follower follower;


    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.update();
    }
}
