package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.overclock.commands.FlipperCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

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

    private Double power = 1.0d;

    private boolean isAuto = false;

    double getBatteryVoltage() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }
        return result;
    }

    @Override
    public void initialize() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.TELEOP;
        super.reset();

        robot.init(hardwareMap);
        follower = Constants.createFollower(hardwareMap);

        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);

        // Add command triggers here
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(
                new InstantCommand(() -> {
                    robot.shooter.toggleShooter();
//                    power += 0.01;
//                    robot.shooter.setPower(power);
                })
        );

        driver.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new FlipperCommand()
        ).whenReleased(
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
    }

    @Override
    public void run() {
        // Update controller position from panels
        ga1 = g1.asCombinedFTCGamepad(gamepad1);
        ga2 = g2.asCombinedFTCGamepad(gamepad2);

        follower.update();
        if (!isAuto) {
            fieldCentricDrive();
        }
//        Double volts = getBatteryVoltage();

        telemetry.addData("Flipper Position", robot.flipperServo.getRawPosition());

        telemetry.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
//        telemetry.addData("Shooter Power", power);
//        telemetry.addData("kS", (volts - 0.0079) / robot.shooterMotor.getCorrectedVelocity());
//        telemetry.addData("Shooter Voltage", power / volts);
//        telemetry.addData("Battery Voltage", volts);
        telemetry.addData("Target Velocity", MConstants.MAX_SHOOTER_TPS);
        telemetry.addData("Max TPS", robot.shooterMotor.ACHIEVABLE_MAX_TICKS_PER_SECOND);
        updateTelemetry(telemetry);
        super.run();
    }

    private void fieldCentricDrive() {
        double y = -gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;


        double botHeading = follower.getHeading();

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
