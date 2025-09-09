package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class TeleOP_marco_boo extends LinearOpMode {

    boolean flyGateHelperToggle = false;   // tracks fly/gate/helper state
    boolean intakeToggle = false;          // tracks intake state

    boolean prevLeftBumper = false;        // tracks previous bumper press
    boolean prevRightBumper = false;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeft");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeft");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRight");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRight");
        DcMotorEx fly = hardwareMap.get(DcMotorEx.class, "fly");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        Servo gate = hardwareMap.servo.get("gate");
        CRServo helper = hardwareMap.get(CRServo.class,"helper");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        waitForStart();

        gate.setPosition(0.65);

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // RESET YAW
            if (gamepad1.options) {
                imu.resetYaw();
            }

            // --- TOGGLE FLY/GATE/HELPER (left bumper) ---
            if (gamepad1.left_bumper && !prevLeftBumper) {   // just pressed
                flyGateHelperToggle = !flyGateHelperToggle;   // flip toggle
                if (flyGateHelperToggle) {
                    fly.setPower(-1);
                    gate.setPosition(0.3);
                    helper.setPower(-1);
                } else {
                    fly.setPower(0);
                    gate.setPosition(0.65);
                    helper.setPower(0);
                }
            }
            prevLeftBumper = gamepad1.left_bumper;   // save state

            // --- TOGGLE INTAKE (right bumper) ---
            if (gamepad1.right_bumper && !prevRightBumper) {
                intakeToggle = !intakeToggle;
                if (intakeToggle) {
                    intake.setPower(0.6);
                } else {
                    intake.setPower(0);
                }
            }
            prevRightBumper = gamepad1.right_bumper;

            // --- FIELD-CENTRIC DRIVE ---
            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            rotX *= 1.1;

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);
        }
    }
}
