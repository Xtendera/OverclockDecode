package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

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
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.AbstractMap;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

@TeleOp(name = "VelocityTableTuner")
public class VelocityTableTuner extends CommandOpMode {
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

    private final ArrayList<Map.Entry<Double, Double>> velPairs = new ArrayList<>();
    private final ArrayList<Map.Entry<Double, Double>> hoodPairs = new ArrayList<>();

//    private List<Double> distances = new ArrayList<Double>();
//    private List<Double> velocities = new ArrayList<Double>();
//    private List<Double> hoods = new ArrayList<Double>();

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

        driver.getGamepadButton(GamepadKeys.Button.B).whenPressed(() -> {
            robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getXComponent());
        });

        driver.getGamepadButton(GamepadKeys.Button.X).whenPressed(() -> {

            Pose rPose = follower.getPose();

            double robotX = rPose.getX();
            double robotY = rPose.getY();
            double heading = rPose.getHeading();

            double shooterX = robotX + (MConstants.SHOOTER_OFFSET.getX() * Math.cos(heading - (Math.PI * 0.5))) + (MConstants.SHOOTER_OFFSET.getY() * Math.sin(heading - (Math.PI * 0.5)));
            double shooterY = robotY + (MConstants.SHOOTER_OFFSET.getY() * Math.cos(heading - (Math.PI * 0.5))) - (MConstants.SHOOTER_OFFSET.getX() * Math.sin(heading - (Math.PI * 0.5)));

            Pose shooterPose = new Pose(shooterX, shooterY);

            double distance = shooterPose.distanceFrom(robot.fromRed(MConstants.GOAL_POS));
            double velocity = robot.shooter.getTargetVel();
            double hood = robot.hoodServo.get();

            velPairs.add(new AbstractMap.SimpleEntry<>(distance, velocity));
            hoodPairs.add(new AbstractMap.SimpleEntry<>(distance, hood));

            velPairs.sort(Comparator.comparingDouble(Map.Entry::getKey));
            hoodPairs.sort(Comparator.comparingDouble(Map.Entry::getKey));
        });

//        Trigger leftTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.02f);
//        leftTrigger.whenActive(
//                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER))
//        ).whenInactive(
//                new InstantCommand(() -> robot.intake.stopIntake())
//        );
//
//        Trigger rightTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.02f);
//        rightTrigger.whenActive(
//                new InstantCommand(() -> robot.intake.setIntakePower(-MConstants.INTAKE_POWER))
//        ).whenInactive(
//                new InstantCommand(() -> robot.intake.stopIntake())
//        );
        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whileHeld(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)).whenInactive(() -> robot.intake.setIntakePower(0.0));
    }

    @Override
    public void run() {
        // Update controller position from panels
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        follower.update();
        MConstants.robotPos = follower.getPose();
//        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());
        robot.shooter.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

//        robot.shooter.updateShooterPower();

        if(driver.getButton(GamepadKeys.Button.RIGHT_BUMPER)) {
            robot.hoodServo.set(robot.hoodServo.get() + 0.001d);
        } else if(driver.getButton(GamepadKeys.Button.LEFT_BUMPER)) {
            robot.hoodServo.set(robot.hoodServo.get() - 0.001d);
        }

        robot.shooter.setShooterVel(robot.shooter.getTargetVel() + (4 * (driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER))));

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
        telemetry.addData("Hood Position", robot.hoodServo.get());
        telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());


        telemetry.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        telemetry.addData("Target Velocity", robot.shooter.getTargetVel());
        telemetry.addData("Max TPS", robot.shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND);

        telemetry.addData("Velocity Pairs (d, v)", velPairs);
        telemetry.addData("Hood Pairs (d, h)", hoodPairs);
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
