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
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.globals.Util;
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

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.forceIntakePower(0.0d);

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

        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(() -> {
            robot.shooter.disableTracking();
        });

        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(() -> {
            robot.shooter.enableTracking();
        });

        operator.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
                new InstantCommand(() -> {
                    Pose currPose = follower.getPose();
                    follower.setPose(new Pose(currPose.getX(), currPose.getY(), Math.toRadians(90)));
                })
        );

        // Add command triggers here

        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
                new InstantCommand(() -> {
//                    if (!robot.aprilTag.isTracking) {
//                        gamepad1.rumble(400);
//                        return;
//                    }
//                    follower.setPose(robot.aprilTag.aprilPose);
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                new TurnCommand(follower, Math.toRadians(Math.round(Math.toDegrees(follower.getHeading()) / 90) * 90), false)
        );

        driver.getGamepadButton(GamepadKeys.Button.SHARE).whileActiveContinuous(
                new InstantCommand(() -> {
                    follower.setPose(robot.fromRed(new Pose(9, 8, Math.toRadians(0))));
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.A).whileActiveContinuous(
                new InstantCommand(() -> {
//                    if (robot.sensorFlipper.getColorSensor().getLightDetected() <= 0.05f) {
//                        gamepad1.rumble(400);
//                    }
//                    if ((!robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD) && MConstants.GOAL_POS.distanceFrom(follower.getPose()) > MConstants.RAPID_SHOOT_MAX)
//                        || !Util.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.motorEx.getTargetPosition(), MConstants.TURRET_POS_THRESHOLD)) {
//                        gamepad1.rumbleBlips(2);
//                        robot.shooter.setGate(MConstants.GATE_CLOSE);
//                        robot.shooter.setKicker(0.0d);
//                        return;
//                    }
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    if (robot.detector.isInFarZone(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading())) {
                        robot.shooter.setKicker(MConstants.FAR_KICKER_POWER);
                        robot.intake.forceIntakePower(MConstants.FAR_INTAKE_POWER);
                    } else {
                        robot.shooter.setKicker(MConstants.KICKER_POWER);
                        robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
                    }
                })
        ).whenInactive(() -> {
            robot.shooter.setGate(MConstants.GATE_CLOSE);
            robot.shooter.setKicker(0.0d);
            robot.intake.forceIntakePower(0.0d);
        });

        Trigger leftTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.02f);
        leftTrigger.whileActiveContinuous(
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER))
        ).whenInactive(
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.forceIntakePower(-0.6)),
                                new WaitCommand(25),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        ),
                        new InstantCommand(() -> robot.intake.stopIntake()),
                        () -> robot.intake.isFull()
                )
        );

        Trigger rightTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.02f);
        rightTrigger.whenActive(
                new InstantCommand(() -> robot.intake.forceIntakePower(-MConstants.INTAKE_POWER))
        ).whenInactive(
                new InstantCommand(() -> robot.intake.stopIntake())
        );

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenActive(() -> {
            robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
        }).whenInactive(() -> {
            robot.intake.forceIntakePower(0.0);
        });
    }

    @Override
    public void run() {

        follower.update();
        robot.detector.update(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading());
        MConstants.robotPos = follower.getPose();
        CommandScheduler.getInstance().run();

//        if (robot.aprilTag.isTracking) {
//            follower.setPose(robot.aprilTag.fuseWithAprilPose(follower.getPose()));
////            follower.setPose(robot.aprilTag.aprilPose);
//        }

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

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
        telemetry.addData("Alliance", MConstants.ALLIANCE_COLOR);
        telemetry.addLine();
        telemetry.addData("April Tag Pos", robot.aprilTag.aprilPose);
        telemetry.addData("Motif", MConstants.PATTERN);
        telemetry.addData("April Tag Detections", robot.aprilTag.detections);
        telemetry.addData("Robot Pos", follower.getPose());
        telemetry.addData("Is In Launch Zone?", robot.detector.isInLaunchZone(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading()));
        telemetry.addLine();
        telemetry.addData("New Angle", Math.toDegrees(robot.shooter.newGoalX));
        telemetry.addData("Old Angle", Math.toDegrees(robot.shooter.newGoalY));
        telemetry.addLine();
        telemetry.addData("Gate Position", robot.gateServo.get());
        telemetry.addData("Hood Position", robot.hoodServo.get());
        telemetry.addLine();
        telemetry.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        telemetry.addData("Target Shooter Velocity", robot.shooter.getTargetVel());
        telemetry.addLine();
        telemetry.addData("FrontLeft Power Draw", robot.FLmotor.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("FrontRight Power Draw", robot.FRmotor.motorEx.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("BackLeft Power Draw", robot.BLmotor.motorEx.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("BackRight Power Draw", robot.BRmotor.motorEx.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake Power Draw", robot.intakeMotor.motorEx.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Turret Power Draw", robot.turretMotor.motorEx.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Shooter Power Draw", robot.shooterMotor.motorEx.getCurrent(CurrentUnit.AMPS));

        telemetry.addLine();
        telemetry.addData("Is Auto?", isAuto);
        telemetry.addData("Is Holding?", isHolding);
        telemetry.addLine();
        telemetry.addData("Turret Calculated Set", robot.turretMotor.motorEx.getTargetPosition());
        telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
        telemetry.addData("turret deg", Math.toDegrees(robot.turretMotor.getCurrentPosition() / MConstants.TURRET_KP));
        telemetry.addData("Max TPS", robot.shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND);
        telemetry.addData("Sensor 1 State", robot.intake.isSense1());

        telemetry.addData("Sensor 2 State", robot.intake.isSense2());
        telemetry.addData("Sensor 3 State", robot.intake.isSense3());
        telemetry.addData("Flipper Holding", robot.shooter.isHolding);
        telemetry.addLine();
        telemetry.addData("Is Rapid-Firing?", MConstants.GOAL_POS.distanceFrom(follower.getPose()) > MConstants.RAPID_SHOOT_MAX);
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
