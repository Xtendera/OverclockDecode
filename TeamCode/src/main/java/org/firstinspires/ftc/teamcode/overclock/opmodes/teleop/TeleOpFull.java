package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop;

import android.util.Size;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.ftcrobotcontroller.BuildConfig;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.globals.RobotKalmanFilter;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "TeleOpFull", group = "AAA")
public class TeleOpFull extends CommandOpMode {
    private final JoinedTelemetry tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

    private Position cameraPosition = new Position(DistanceUnit.INCH,
            -0.7165, 7.294, 11.516, 0);

    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
            0, -65, 0, 0);

    public Pose aprilPose = new Pose();
    public int detections = 0;
    private final GamepadManager g1 = PanelsGamepad.INSTANCE.getFirstManager();
    private final GamepadManager g2 = PanelsGamepad.INSTANCE.getSecondManager();

    private boolean isShooting = false;

    private boolean slowMode = false;

    private final Robot robot = Robot.getInstance();

    private Follower follower;

    private RobotKalmanFilter kalmanFilter;

    private GamepadEx driver;

    @Override
    public void initialize() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.TELEOP;
        super.reset();

        try {
            java.text.SimpleDateFormat iso = new java.text.SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss.SSSZ", java.util.Locale.ROOT);
            java.util.Date buildDate = iso.parse(BuildConfig.APP_BUILD_TIME);
            java.text.SimpleDateFormat readable = new java.text.SimpleDateFormat("MMM dd, yyyy h:mm a", java.util.Locale.ROOT);
            tele.addData("Build Time", readable.format(buildDate));
        } catch (Exception e) {
            tele.addData("Build Time", BuildConfig.APP_BUILD_TIME);
        }

        robot.init(hardwareMap);
        com.seattlesolvers.solverslib.command.Robot.enable();
        follower = Constants.createFollower(hardwareMap);
        try {
            MConstants.robotPos.getY();

        } catch (Exception e) {
            // pose is null
            MConstants.robotPos = robot.fromRed(new Pose(80, 9, Math.toRadians(90)));
        }

        robot.shooter.enableAutomatic();

        follower.setStartingPose(MConstants.robotPos);
        follower.update();

        kalmanFilter = new RobotKalmanFilter(MConstants.robotPos, 0.5, 0.001, 1.5);

        telemetry.setMsTransmissionInterval(400);

//        initAprilTag();

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.forceIntakePower(0.0d);
//        Gamepad ga1 = g1.asCombinedFTCGamepad(gamepad1);
//        Gamepad ga2 = g2.asCombinedFTCGamepad(gamepad2);

        driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Operator controls

        // Add command triggers here

        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
                () -> follower.setPose(robot.fromRed(new Pose(128.5, 79, Math.toRadians(0)))));

        driver.getGamepadButton(GamepadKeys.Button.SHARE).whenPressed(
                () -> follower.setPose(robot.fromRed(new Pose(9, 8, Math.toRadians(0))))

        );

        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                () -> robot.shooter.toggleTracking()
        );

        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(
                () -> follower.setPose(robot.fromRed(new Pose(33, 8, Math.toRadians(0)))));

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(() -> slowMode = true)
                .whenInactive(() -> slowMode = false);

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whileActiveContinuous(
                new InstantCommand(() -> {
                    MConstants.resetCache = true;
                    if (!isShooting && !robot.thres(robot.shooter.getCurrVel(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD) && follower.getVelocity().getMagnitude() < 4.0f) {
                        gamepad1.rumble(200);
                        return;
                    }

                    if (!isShooting && !robot.thres(robot.shooter.turretController.getTargetPosition(), robot.shooter.getTurretPos(), 12)) {
                        gamepad1.rumble(200);
                        return;
                    }

                    isShooting = true;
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
            isShooting = false;
            robot.shooter.setGate(MConstants.GATE_CLOSE);
            robot.shooter.setKicker(0.0d);
            robot.intake.forceIntakePower(0.0d);
        });

        // --------------------

        Trigger leftTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.02f);
        leftTrigger.whileActiveContinuous(
                () -> {
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    if (robot.intake.isFull()) {
                        gamepad1.rumble(200);
                    }
                }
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
                () -> {
                    MConstants.resetCache = true;
                    robot.intake.forceIntakePower(-MConstants.INTAKE_POWER);
                }
        ).whenInactive(
                () -> robot.intake.stopIntake()
        );

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenActive(() ->
                {
                    MConstants.resetCache = true;
                    robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
                }
        ).whenInactive(() ->
            robot.intake.forceIntakePower(0.0)
        );
    }

    @Override
    public void end() {
//        visionPortal.close();
    }

    @Override
    public void run() {

        follower.update();
//        updateAprilTag();
        robot.limelight.updatePos(follower.getHeading());
        robot.detector.update(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading());
        Pose currPose = follower.getPose().copy();
        if (!robot.thres(currPose.getX(), 0, 0.5) && !robot.thres(currPose.getY(), 0, 0.5)) {
            MConstants.robotPos = currPose;
        }
        CommandScheduler.getInstance().run();

        if (robot.limelight.isTracking) {
//            follower.setPose(robot.aprilTag.fuseWithAprilPose(follower.getPose()));
//            Pose fused = fusePoses(follower.getPose(), robot.limelight.MT2Pose);
//            follower.setPose(robot.limelight.MT1Pose);
//            follower.setPose(robot.aprilTag.aprilPose);
        }

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), new Vector());

        fieldCentricDrive();


        tele.clear();
        tele.addData("Alliance", MConstants.ALLIANCE_COLOR);
        tele.addLine();
        tele.addData("Distance from Goal", follower.getPose().distanceFrom(robot.fromRed(MConstants.GOAL_POS)));
        tele.addLine();
        tele.addData("Robot Pos", follower.getPose());
        tele.addData("Limelight Pos", robot.limelight.MT1Pose);
        tele.addData("isTracking", robot.limelight.isTracking);
        tele.addLine();
        tele.addData("Is In Launch Zone?", robot.detector.isInLaunchZone(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading()));
        tele.addLine();
        tele.addData("Gate Position", robot.gateServo.get());
        tele.addData("Hood Position", robot.hoodServo.get());
        tele.addLine();
        tele.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        tele.addData("Target Shooter Velocity", robot.shooter.getTargetVel());
        tele.addLine();
        tele.addData("Shooter Right Current", robot.shooter.getCurrent1());
        tele.addData("Shooter Left Current", robot.shooter.getCurrent2());
        tele.addData("Turret Current", robot.shooter.getTurretCurrent());
        tele.addLine();
        tele.addData("Turret Calculated Set", robot.shooter.turretController.getTargetPosition());
        tele.addData("Turret Position", robot.turretMotor.getCurrentPosition());
        tele.addData("Turret Deg", Math.toDegrees(robot.turretMotor.getCurrentPosition() / MConstants.TURRET_KP));
        tele.addLine();
        tele.addData("Sensor 1 State", robot.intake.isSense1());
        tele.addData("Sensor 2 State", robot.intake.isSense2());
        tele.addData("Sensor 3 State", robot.intake.isSense3());
        tele.addLine();

        updateTelemetry(tele);
        super.run();
    }

    /**
     * Fuses odometry and AprilTag pose estimates using the Kalman filter.
     *
     * @param odomPose  current pose from the odometry localizer
     * @param tagPose   current pose reported by the AprilTag pipeline
     * @return          fused pose estimate
     */
    public Pose fusePoses(Pose odomPose, Pose tagPose) {
        kalmanFilter.updateWithOdometry(odomPose);
        kalmanFilter.updateWithAprilTag(tagPose);
        return kalmanFilter.getPose();
    }

    private void fieldCentricDrive() {
        double mult = 1.0f;
        if (slowMode) {
            mult = 0.3f;
        }
        double y = -(Math.pow(gamepad1.left_stick_y, 3) * mult); // Remember, Y stick value is reversed
        double x = Math.pow(gamepad1.left_stick_x, 3) * mult;
        double rx = Math.pow(gamepad1.right_stick_x, 3) * mult;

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
