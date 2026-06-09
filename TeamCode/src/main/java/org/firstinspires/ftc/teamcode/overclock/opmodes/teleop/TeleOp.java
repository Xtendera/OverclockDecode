package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.ftcrobotcontroller.BuildConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.PositionKalmanFilter;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "AAA")
public class TeleOp extends CommandOpMode {
    private final JoinedTelemetry tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    private final Robot robot = Robot.getInstance();
    private final Pose farAutoPose = new Pose(92, 12);
    private PositionKalmanFilter kf;
    private long lastFlip = 0;
    private boolean isShooting = false;
    private boolean slowMode = false;
    private boolean autoDrive = false;
    private boolean sortMode = false;
    private boolean greenSelected = false;
    private Follower follower;
    private GamepadEx driver;

    //Caleb Additions v
    private double prevXPower = 0.0;
    private double prevYPower = 0.0;
    //Caleb Additions ^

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

        // Check if robotPos is null, replace with a default position
        if (MConstants.robotPos == null) {
            MConstants.robotPos = robot.fromRed(new Pose(80, 9, Math.toRadians(90)));
        }
        robot.shooter.enableAutomatic();

        follower.setStartingPose(MConstants.robotPos);
        follower.update();

        kf = new PositionKalmanFilter(MConstants.robotPos.getX(), MConstants.robotPos.getY(), 5.0, 0.1, 2.0);

        telemetry.setMsTransmissionInterval(400);

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.forceIntakePower(0.0d);

        driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Operator controls

        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                () -> robot.shooter.turretOffset = 0.0f
        );

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whileActiveContinuous(
                () -> robot.shooter.turretOffset -= 1.0f
        );

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whileActiveContinuous(
                () -> robot.shooter.turretOffset += 1.0f
        );

        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(() -> sortMode = !sortMode);
        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(() -> greenSelected = true);
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(() -> greenSelected = false);

        // Add command triggers here

//        driver.getGamepadButton(GamepadKeys.Button.OPTIONS).whenPressed(
//                () -> follower.;

        driver.getGamepadButton(GamepadKeys.Button.SHARE).whenPressed(
                () -> follower.setPose(robot.fromRed(new Pose(9, 8, Math.toRadians(0))))

        );

        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                () -> robot.shooter.toggleTracking()
        );

        driver.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(
                () -> MConstants.ALLIANCE_COLOR = (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED)
                        ? MConstants.AllianceColor.BLUE
                        : MConstants.AllianceColor.RED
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
                    if (!sortMode) {
                        isShooting = true;
                        robot.shooter.setGate(MConstants.GATE_OPEN);

                        robot.shooter.setKicker(MConstants.KICKER_POWER);
                        robot.intake.forceIntakePower(MConstants.INTAKE_POWER);
                        return;
                    }

                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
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
                    if (robot.intakeMotor.getCurrent(CurrentUnit.AMPS) >= 6.0f) {
                        robot.ejector.set(MConstants.EJECTOR_OUT);
                        robot.intake.setIntakePower(0.0d);
                        lastFlip = System.currentTimeMillis();
                    } else if (System.currentTimeMillis() >= lastFlip + 200) {
                        robot.ejector.set(MConstants.EJECTOR_IN);
                        robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    }

                    if (robot.intake.isFull()) {
                        gamepad1.rumble(200);
                    }
                }
        ).whenInactive(
                new SequentialCommandGroup(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.forceIntakePower(-0.45)),
                                new InstantCommand(() -> robot.ejector.set(MConstants.EJECTOR_OUT)),
                                new WaitCommand(75),
                                new InstantCommand(() -> robot.intake.stopIntake()),
                                new InstantCommand(() -> robot.ejector.set(MConstants.EJECTOR_IN))
                        ),
                        new InstantCommand(() -> robot.intake.stopIntake())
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
    public void run() {

        if (robot.limelight.getState() != LimeLight.LLStates.TAG) {
            robot.limelight.switchState(LimeLight.LLStates.TAG);
        }
        follower.update();

        Pose currPose = follower.getPose();

        if (!robot.thres(currPose.getX(), 0, 0.5) && !robot.thres(currPose.getY(), 0, 0.5)) {
            MConstants.robotPos = currPose;
        }

        robot.limelight.update();
        robot.detector.update(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading());
        CommandScheduler.getInstance().run();

        kf.predictStep();
        kf.updateOdometry(follower.getPose().getX(), follower.getPose().getY());
        if (robot.limelight.isTracking && follower.getVelocity().getMagnitude() < 4.0f && robot.limelight.MT2Pose.distanceFrom(follower.getPose()) < 4.5f) {
            kf.updateAprilTag(robot.limelight.MT2Pose.getX(), robot.limelight.MT2Pose.getY());
        }

        double[] pos = kf.getPosition();
//        follower.setPose(new Pose(pos[0], pos[1], follower.getHeading()));
        MConstants.correctedPos = new Pose(pos[0], pos[1], follower.getHeading());

        robot.shooter.sorting = sortMode;
        robot.shooter.isGreen = greenSelected;
        robot.pixel.sortMode = sortMode;
        robot.pixel.isGreen = greenSelected;
        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), follower.getAcceleration().copy(), follower.getAngularVelocity(), true);

        if ((autoDrive || follower.isBusy()) && (!robot.thres(driver.getLeftX(), 0.0, 0.01) || !robot.thres(driver.getLeftY(), 0.0, 0.01))) {
            autoDrive = false;
            follower.breakFollowing();
        }
        if (autoDrive && !follower.isBusy()) {
            follower.holdPoint(new Pose(farAutoPose.getX(), farAutoPose.getY(), follower.getHeading()));
        }

        if (!autoDrive) {
            fieldCentricDrive();
        }

        tele.clear();
        tele.addData("Position Output", robot.shooter.positionalOutput);
        tele.addData("Position PIDF", robot.turretMotor.motorEx.getPIDFCoefficients(DcMotor.RunMode.RUN_TO_POSITION));
        tele.addData("Position PIDF", robot.turretMotor.motorEx.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        tele.addLine();
        tele.addData("Alliance", MConstants.ALLIANCE_COLOR);
        tele.addLine();
        tele.addData("Distance from Goal", follower.getPose().distanceFrom(MConstants.goalPose()));
        tele.addLine();
        tele.addData("Robot Pos", follower.getPose());
        tele.addData("Corrected Pos", MConstants.correctedPos);
        tele.addData("Limelight Pos", robot.limelight.MT2Pose);
        tele.addData("isTracking", robot.limelight.isTracking);
        tele.addLine();
        tele.addData("Is In Launch Zone?", robot.detector.isInLaunchZone(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading()));
        tele.addLine();
        tele.addData("Gate Position", robot.gateServo.get());
        tele.addData("Hood Position", robot.hoodServo.get());
        tele.addData("Ejector Position:", robot.ejector.get());
        tele.addLine();
        tele.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        tele.addData("Target Shooter Velocity", robot.shooter.getTargetVel());
        tele.addLine();
        tele.addData("Intake Current", robot.intakeMotor.getCurrent(CurrentUnit.AMPS));
        tele.addLine();
        tele.addData("Turret Offset", robot.shooter.turretOffset);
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

    private void fieldCentricDrive() {
        double mult = 1.0f;
        double turnMult = 1.0f;
        if (slowMode) {
            mult = 0.3f;
            turnMult = 0.15f;
        }
        double y = -(Math.pow(gamepad1.left_stick_y, 3) * mult); // Remember, Y stick value is reversed
        double x = Math.pow(gamepad1.left_stick_x, 3) * mult;
        double rx = Math.pow(gamepad1.right_stick_x, 3) * turnMult;

        double botHeading = follower.getHeading() + Math.toRadians(180);
        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            botHeading = follower.getHeading();
        }

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);



        rotX = rotX * 1.1;  // Counteract imperfect strafing



        //Caleb additions v
        //Rot X and Y are the robot's relative movements
        //Make sure that x and y can't decrease too rapidly
        double maxChange = 200; // Maximum change per loop iteration

        if(prevXPower > 0 && rotX < prevXPower){
            //Going forward and trying to slow down, limit deceleration
            //If the current power is a smaller change than the max change, allow it, otherwise limit it to the max change
            rotX = Math.max(rotX, prevXPower - maxChange);
        }
        else if(prevXPower < 0 && rotX > prevXPower){
            //Going backward and trying to slow down, limit deceleration
            //If the current power is a smaller change than the max change, allow it, otherwise limit it to the max change
            rotX = Math.min(rotX, prevXPower + maxChange);
        }

        if(prevYPower > 0 && rotY < prevYPower){
            //Going forward and trying to slow down, limit deceleration
            //If the current power is a smaller change than the max change, allow it, otherwise limit it to the max change
            rotY = Math.max(rotY, prevYPower - maxChange);
        }
        else if(prevYPower < 0 && rotY > prevYPower){
            //Going backward and trying to slow down, limit deceleration
            //If the current power is a smaller change than the max change, allow it, otherwise limit it to the max change
            rotY = Math.min(rotY, prevYPower + maxChange);
        }

        //rotX = prevXPower + Math.max(-maxChange, Math.min(rotX - prevXPower, maxChange));
        //rotY = prevYPower + Math.max(-maxChange, Math.min(rotY - prevYPower, maxChange));
        prevXPower = rotX;
        prevYPower = rotY;
        //Caleb additions ^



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
