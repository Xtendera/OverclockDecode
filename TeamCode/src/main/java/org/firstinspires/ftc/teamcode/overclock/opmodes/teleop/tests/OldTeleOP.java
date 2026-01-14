package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.Supplier;

//@TeleOp(name="TeleOP", group = "AAA")
public class OldTeleOP extends OpMode {

    private Follower follower;
    private DcMotor leftFront, rightFront, leftBack, rightBack;

    private Supplier<PathChain> pathChain;
    private boolean automatedDrive = false;

    private GamepadManager g1 = PanelsGamepad.INSTANCE.getFirstManager();
    private GamepadManager g2 = PanelsGamepad.INSTANCE.getSecondManager();

    private Gamepad ga1;
    private Gamepad ga2;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.update();
    }


    @Override
    public void start() {
    }

    @Override
    public void loop() {
        follower.update();

        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);
        if (!automatedDrive) {
            follower.setTeleOpDrive(
                    -ga1.left_stick_y,
                    -ga1.left_stick_x,
                    -ga1.right_stick_x,
                    false // Robot Centric
            );
        }

        if (gamepad1.aWasPressed()) {
            follower.followPath(pathChain.get(), true);
            automatedDrive = true;
        }

        if (automatedDrive && !follower.isBusy()) {
            follower.holdPoint(new Pose(0, 0, Math.toRadians(45)));
//            follower.startTeleopDrive(true);
//            automatedDrive = false;
        }

        //follower.getVelocity().getMagnitude() < 0.5f ||
        if (automatedDrive && (gamepad1.bWasPressed())) {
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
