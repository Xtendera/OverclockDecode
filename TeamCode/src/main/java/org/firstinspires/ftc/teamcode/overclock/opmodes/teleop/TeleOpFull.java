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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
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
    private GamepadManager g1 = PanelsGamepad.INSTANCE.getFirstManager();
    private GamepadManager g2 = PanelsGamepad.INSTANCE.getSecondManager();

    private Gamepad ga1;
    private Gamepad ga2;

    private final Robot robot = Robot.getInstance();

    private Follower follower;

    private GamepadEx driver;
    private GamepadEx operator;

    private boolean isAuto = false;
    private boolean isHolding = false;

    private Supplier<PathChain> jumper;
    private Supplier<PathChain> dunk;
    private Supplier<PathChain> corner;
    private Supplier<PathChain> s3;
    private Supplier<PathChain> park;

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

    @Override
    public void initialize() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.TELEOP;
        super.reset();

        robot.init(hardwareMap);
        com.seattlesolvers.solverslib.command.Robot.enable();
        follower = Constants.createFollower(hardwareMap);
        try {
            MConstants.robotPos.getY();

        } catch (Exception e) {
            // pose is null
            MConstants.robotPos = robot.fromRed(new Pose(80, 9, Math.toRadians(90)));
        }
        follower.setStartingPose(MConstants.robotPos);
        follower.update();
        jumper = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(72, 83)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(43.5d)), 0.85f))
                .build();
        dunk = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(91, 109)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(34.0d))))
                .build();
        corner = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(57, 131)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(5.0d))))
                .build();
        s3 = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(85, 17)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(69.0d))))
                .build();
        park = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, robot.fromRed(new Pose(39, 33)))))
                .setHeadingInterpolation(HeadingInterpolator.linear(follower.getHeading(), Math.toRadians(robot.degreesFromRed(90.0d))))
                .build();
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);

        // Operator controls
        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new InstantCommand(() -> {
                    follower.setPose(robot.fromRed(new Pose(80, 9, Math.toRadians(90))));
                })
        );

        // Add command triggers here

        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
                new InstantCommand(() -> {
                    Pose currPose = follower.getPose();
                    follower.setPose(new Pose(currPose.getX(), currPose.getY(), Math.toRadians(90)));
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.SHARE).whileActiveContinuous(
                new InstantCommand(() -> {
                    follower.setPose(robot.fromRed(new Pose(9, 8, Math.toRadians(0))));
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
                    // Math.abs(robot.shooterMotor.getVelocity() - robot.shooter.getTargetVel()) > MConstants.SHOOTER_TPS_THRESHOLD
//                    robot.intake.setIntakePower(MConstants.intakePower);
                    if (robot.sensor3.getColorSensor().getLightDetected() <= 0.05f) {
                        gamepad1.rumble(400);
                    }
                    if (!robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                        gamepad1.rumbleBlips(2);
                        return;
                    }
                    robot.shooter.setFlipper(MConstants.FLIPPER_UP);
                })
        ).whenInactive(
                new InstantCommand(() -> {
                    robot.shooter.setFlipper(MConstants.FLIPPER_DOWN);
                    robot.intake.setIndexPower(0.0d);
                })
        );

        Trigger leftTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.02f);
        leftTrigger.whileActiveContinuous(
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
                    follower.followPath(jumper.get());
                    currPath = robot.fromRed(new Pose(72, 83, Math.toRadians(41)));
                    isAuto = true;
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new InstantCommand(() -> {
                    follower.followPath(dunk.get());
                    currPath = robot.fromRed(new Pose(91, 109, Math.toRadians(34)));
                    isAuto = true;
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.X).whenPressed(() -> {
            follower.followPath(corner.get());
            currPath = robot.fromRed(new Pose(57, 131, Math.toRadians(5)));
            isAuto = true;
        });

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(() -> {
            follower.followPath(s3.get());
            currPath = robot.fromRed(new Pose(85, 17, Math.toRadians(69)));
            isAuto = true;
        });

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(() -> {
            follower.followPath(park.get());
            currPath = robot.fromRed(new Pose(39, 33, Math.toRadians(90)));
            isAuto = true;
        });

        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(
                new InstantCommand(() -> {
                    robot.shooter.setShooterVel(MConstants.JUMPER_SHOOTER_TPS);
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                new InstantCommand(() -> {
                    robot.shooter.setShooterVel(MConstants.DUNK_SHOOTER_TPS);
                })
        );
        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(
                new InstantCommand(() -> {
                    robot.shooter.setShooterVel(MConstants.CORNER_SHOOTER_TPS);
                })
        );
    }

    @Override
    public void run() {
        // Update controller position from panels
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        follower.update();
        MConstants.robotPos = follower.getPose();
        robot.shooter.update(follower.getPose());

        // TURRET TRACKING

        // END OF TURRET TRACKING

        if ((isAuto || isHolding) && (gamepad1.left_stick_x > 0.01f || gamepad1.left_stick_y > 0.01f)) {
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
        telemetry.addData("Target Velocity", robot.shooter.getTargetVel());
//        telemetry.addData("Turret error: ", Math.toDegrees(turretError));
        telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
        telemetry.addData("Turret Radians", robot.turretMotor.getCurrentPosition() / MConstants.TURRET_KP);
        telemetry.addData("turret deg", Math.toDegrees(robot.turretMotor.getCurrentPosition() / MConstants.TURRET_KP));
//        telemetry.addData("dt heading", Math.toDegrees(robot.shooter.heading))
        telemetry.addData("Max TPS", robot.shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND);
        telemetry.addData("Index 1 Power", robot.indexServo1.get());
        telemetry.addData("Index 2 Power", robot.indexServo2.get());
        telemetry.addData("Sensor 2 State", robot.sensor2.getColorSensor().getLightDetected() > 0.05f);
        telemetry.addData("Sensor 3 State", robot.sensor3.getColorSensor().getLightDetected() > 0.05f);
        updateTelemetry(telemetry);
        super.run();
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
//        robot.turretMotor.set(0d);
    }
}
