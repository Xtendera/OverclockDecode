package org.firstinspires.ftc.teamcode.overclock.teleOP;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.Supplier;

@TeleOp(name="TeleOP", group = "AAA")
public class TeleOP extends OpMode {
    private Follower follower;

    private Supplier<PathChain> pathChain;
    private boolean automatedDrive = false;




    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.update();

        pathChain = () -> follower.pathBuilder() //Lazy Curve Generation
                .addPath(new Path(new BezierLine(follower::getPose, new Pose(0, 0))))
                .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(0), 0.8))
                .build();
    }


    @Override
    public void start() {
        follower.startTeleopDrive(true);
    }

    @Override
    public void loop() {
        follower.update();
        if (!automatedDrive) {
            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    false // Robot Centric
            );
        }

        if (gamepad1.aWasPressed()) {
            follower.followPath(pathChain.get(), 1f, true);
            automatedDrive = true;
        }

        if (automatedDrive && !follower.isBusy()) {
            follower.holdPoint(new Pose(0, 0, Math.toRadians(45)));
//            follower.startTeleopDrive(true);
//            automatedDrive = false;
        }

        if (automatedDrive && gamepad1.bWasPressed()) {
            follower.startTeleopDrive(true);
            automatedDrive = false;
        }


        telemetry.addData("Position", follower.getPose());
        telemetry.addData("Automatic Movement", automatedDrive);
        telemetry.addData("Voltage", follower.drivetrain.getVoltage());
        telemetry.addData("Nominal Voltage", follower.drivetrain.getNominalVoltage());
        telemetry.update();
    }
}
