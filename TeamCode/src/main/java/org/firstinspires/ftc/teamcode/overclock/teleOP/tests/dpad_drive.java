package org.firstinspires.ftc.teamcode.overclock.teleOP.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

//@TeleOp(name = "dpad drive", group = "Linear Opmode")
public class dpad_drive extends LinearOpMode {

    // Declare motors
    private DcMotor frontLeft = null;
    private DcMotor frontRight = null;
    private DcMotor backLeft = null;
    private DcMotor backRight = null;

    @Override
    public void runOpMode() {
        // Initialize hardware
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        double frontLeftPower = 0;
        double backLeftPower = 0;
        double frontRightPower = 0;
        double backRightPower = 0;

        // Reverse left side so forward is consistent
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
//        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.dpad_up){
                frontRightPower = 1;
                frontLeftPower = 1;
                backRightPower = 1;
                backLeftPower = 1;
            } else if (gamepad1.dpad_down) {
                frontRightPower = -1;
                frontLeftPower = -1;
                backRightPower = -1;
                backLeftPower = -1;
            } else if (gamepad1.dpad_left) {
                frontRightPower = -1 ;
                frontLeftPower = 1 ;
                backRightPower = -1 ;
                backLeftPower = 1 ;
            } else if (gamepad1.dpad_right) {
                frontRightPower = 1 ;
                frontLeftPower = -1 ;
                backRightPower = 1 ;
                backLeftPower = -1 ;
            } else {
                frontRightPower = 0 ;
                frontLeftPower = 0 ;
                backRightPower = 0 ;
                backLeftPower = 0 ;
            }


            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            telemetry.addData("FL", frontLeftPower);
            telemetry.addData("FR", frontRightPower);
            telemetry.addData("BL", backLeftPower);
            telemetry.addData("BR", backRightPower);
            telemetry.update();
        }
    }
}
