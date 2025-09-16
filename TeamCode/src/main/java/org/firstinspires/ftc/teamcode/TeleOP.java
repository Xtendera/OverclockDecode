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
public class TeleOP extends LinearOpMode {

    boolean flyGateHelperToggle = false;
    boolean intakeToggle = false;

    boolean prevLeftBumper = false;
    boolean prevRightBumper = false;

    boolean fieldCentricMode = true; // default drive mode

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
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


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
            // --- Mode switching ---
            if (gamepad1.a) fieldCentricMode = false; // Robot-centric
            if (gamepad1.b) fieldCentricMode = true;  // Field-centric

            // --- Toggle FLY/GATE/HELPER ---
            if (gamepad1.left_bumper && !prevLeftBumper) {
                flyGateHelperToggle = !flyGateHelperToggle;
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
            prevLeftBumper = gamepad1.left_bumper;

            // --- Toggle INTAKE ---
            if (gamepad1.right_bumper && !prevRightBumper) {
                intakeToggle = !intakeToggle;
                if (intakeToggle) {
                    intake.setPower(0.6);
                } else {
                    intake.setPower(0);
                }
            }
            prevRightBumper = gamepad1.right_bumper;

            // --- DRIVE CONTROL ---
            if (fieldCentricMode) {
                driveFieldCentric(frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor, imu);
            } else {
                driveRobotCentric(frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor);
            }

            // Optional telemetry
            telemetry.addData("Drive Mode", fieldCentricMode ? "Field-Centric (B)" : "Robot-Centric (A)");
            telemetry.addData("Fly/Gate/Helper", flyGateHelperToggle ? "ON" : "OFF");
            telemetry.addData("Intake", intakeToggle ? "ON" : "OFF");
            telemetry.update();
        }
    }

    // --- ROBOT-CENTRIC DRIVE ---
    private void driveRobotCentric(DcMotor lf, DcMotor lb, DcMotor rf, DcMotor rb) {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double frontLeftPower = y + x + rx;
        double frontRightPower = y - x - rx;
        double backLeftPower = y - x + rx;
        double backRightPower = y + x - rx;

        double max = Math.max(Math.abs(frontLeftPower), Math.max(Math.abs(frontRightPower),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        lf.setPower(frontLeftPower);
        lb.setPower(backLeftPower);
        rf.setPower(frontRightPower);
        rb.setPower(backRightPower);
    }

    // --- FIELD-CENTRIC DRIVE ---
    private void driveFieldCentric(DcMotor lf, DcMotor lb, DcMotor rf, DcMotor rb, IMU imu) {
        double y = -gamepad1.left_stick_y; // reversed
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX *= 1.1;

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        lf.setPower(frontLeftPower);
        lb.setPower(backLeftPower);
        rf.setPower(frontRightPower);
        rb.setPower(backRightPower);
    }
}
