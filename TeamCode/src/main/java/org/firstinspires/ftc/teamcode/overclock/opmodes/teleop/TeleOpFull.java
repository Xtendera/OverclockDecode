package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.Supplier;

@TeleOp(name = "TeleOpFull")
public class TeleOpFull extends CommandOpMode {
    public boolean isInit = false;
    private GamepadManager g1 = PanelsGamepad.INSTANCE.getFirstManager();
    private GamepadManager g2 = PanelsGamepad.INSTANCE.getSecondManager();

    private Gamepad ga1;
    private Gamepad ga2;

    private final Robot robot = Robot.getInstance();

    private Follower follower;

    private GamepadEx driver;

    private boolean isAuto = false;
    private boolean isHolding = false;

    private Supplier<PathChain> jumper;
    private Supplier<PathChain> dunk;
    private Supplier<PathChain> corner;

    private Pose currPath;

//    double getBatteryVoltage() {
//        double result = Double.POSITIVE_INFINITY;
//        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
//            double voltage = sensor.getVoltage();
//            if (voltage > 0) {
//                result = Math.min(result, voltage);
//            }
//        }
//        return result;
//    }

    public void initialize_selected() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.TELEOP;
        super.reset();

        robot.init(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(robot.fromRed(new Pose(80, 9, Math.toRadians(90))));
        follower.update();
        jumper = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(72, 83)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(41.0d)), 0.85f))
                .build();
        dunk = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(91, 109)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(34.0d))))
                .build();
        corner = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(57, 131)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(0.0d))))
                .build();
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        driver = new GamepadEx(gamepad1);
//        operator = new GamepadEx(gamepad2);

        // Add command triggers here

        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
                new InstantCommand(() -> {
                    Pose currPose = follower.getPose();
                    follower.setPose(new Pose(currPose.getX(), currPose.getY(), Math.toRadians(90)));
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.SHARE).whileActiveContinuous(
                new InstantCommand(() -> {
                    follower.breakFollowing();
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(
                new InstantCommand(() -> {
                    robot.shooter.toggleShooter();
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.A).whileActiveContinuous(
//                new FlipperCommand()
                new InstantCommand(() -> {
                    if (Math.abs(robot.shooterMotor.getVelocity() - robot.shooter.getCurrVel()) > MConstants.SHOOTER_TPS_THRESHOLD) {
                        gamepad1.rumbleBlips(2);
                        return;
                    }
                    robot.shooter.setFlipper(MConstants.FLIPPER_UP);
                })
        ).whenInactive(
                new InstantCommand(() -> robot.shooter.setFlipper(MConstants.FLIPPER_DOWN))
        );

        Trigger leftTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.02f);
        leftTrigger.whenActive(
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower))
        ).whenInactive(
                new InstantCommand(() -> robot.intake.stopIntake())
        );

        Trigger rightTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.02f);
        rightTrigger.whenActive(
                new InstantCommand(() -> robot.intake.setIntakePower(-MConstants.intakePower))
        ).whenInactive(
                new InstantCommand(() -> robot.intake.stopIntake())
        );

        driver.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                new InstantCommand(() -> {
                    robot.hoodServo.set(MConstants.JUMPER_HOOD);
                    robot.shooter.setShooterVel(MConstants.JUMPER_SHOOTER_TPS);
                    follower.followPath(jumper.get());
                    currPath = robot.fromRed(new Pose(72, 83, Math.toRadians(41)));
                    isAuto = true;
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new InstantCommand(() -> {
                    robot.hoodServo.set(MConstants.DUNK_HOOD);
                    robot.shooter.setShooterVel(MConstants.DUNK_SHOOTER_TPS);
                    follower.followPath(dunk.get());
                    currPath = robot.fromRed(new Pose(91, 109, Math.toRadians(34)));
                    isAuto = true;
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.X).whenPressed(() -> {
            robot.hoodServo.set(MConstants.JUMPER_HOOD);
            robot.shooter.setShooterVel(MConstants.CORNER_SHOOTER_TPS);
            follower.followPath(corner.get());
            currPath = robot.fromRed(new Pose(57, 131, Math.toRadians(0)));
            isAuto = true;
        });

        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(
                new InstantCommand(() -> {
                    robot.hoodServo.set(MConstants.JUMPER_HOOD);
                    robot.shooter.setShooterVel(MConstants.JUMPER_SHOOTER_TPS);
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                new InstantCommand(() -> {
                    robot.hoodServo.set(MConstants.DUNK_HOOD);
                    robot.shooter.setShooterVel(MConstants.DUNK_SHOOTER_TPS);
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(
                new InstantCommand(() -> {
                    robot.hoodServo.set(MConstants.JUMPER_HOOD);
                    robot.shooter.setShooterVel(MConstants.CORNER_SHOOTER_TPS);
                })
        );
    }

    @Override
    public void initialize_loop() {
        if (isInit) return;
        telemetry.addLine("Select Your Alliance! (Press A to Confirm)");
        telemetry.addLine("==============");
        if (gamepad1.dpad_up) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.RED;
        } else if (gamepad1.dpad_down) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.BLUE;
        } else if (gamepad1.a) {
            telemetry.addData("Alliance", MConstants.ALLIANCE_COLOR);
            telemetry.update();
            isInit = true;
            initialize_selected();
            return;
        }

        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            telemetry.addLine("> Red");
            telemetry.addLine("Blue");
        } else if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.BLUE) {
            telemetry.addLine("Red");
            telemetry.addLine("> Blue");
        }
        telemetry.update();
    }

    @Override
    public void run() {
        // Update controller position from panels
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        follower.update();

        if ((isAuto || isHolding) && (gamepad1.left_stick_x > 0.01f || gamepad1.left_stick_y > 0.01f)) {
            robot.shooter.setShooterVel(0);
            follower.breakFollowing();
            isAuto = false;
            isHolding = false;
        }

        if (!isAuto && !isHolding) {
            fieldCentricDrive();
        }

        if (isAuto && !follower.isBusy()) {
            // Switch to hold mode
            follower.holdPoint(currPath);
            isAuto = false;
            isHolding = true;
        }
        telemetry.clear();
        telemetry.addData("Robot Pos", follower.getPose());
        telemetry.addData("Alliance", MConstants.ALLIANCE_COLOR);
        telemetry.addData("Flipper Position", robot.flipperServo.get());
        telemetry.addData("Hood Position", robot.hoodServo.get());

        telemetry.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        telemetry.addData("Is Auto?", isAuto);
        telemetry.addData("Is Holding?", isHolding);
//        telemetry.addData("Shooter Power", power);
//        telemetry.addData("kS", (volts - 0.0079) / robot.shooterMotor.getCorrectedVelocity());
//        telemetry.addData("Shooter Voltage", power / volts);
//        telemetry.addData("Battery Voltage", volts);
        telemetry.addData("Target Velocity", MConstants.JUMPER_SHOOTER_TPS);
        telemetry.addData("Max TPS", robot.shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND);
        updateTelemetry(telemetry);
        super.run();
    }

    @Override
    public void initialize() {

    }

    private void fieldCentricDrive() {
        double y = -gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double botHeading = follower.getHeading() + Math.toRadians(180);
        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            botHeading = follower.getHeading();
        }

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.1;  // Counteract imperfect strafing

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio,
        // but only if at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        robot.FLmotor.set(frontLeftPower);
        robot.BLmotor.set(backLeftPower);
        robot.FRmotor.set(frontRightPower);
        robot.BRmotor.set(backRightPower);
    }
}
