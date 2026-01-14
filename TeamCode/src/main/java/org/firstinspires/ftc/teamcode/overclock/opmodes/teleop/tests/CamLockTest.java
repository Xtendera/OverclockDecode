package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

//import com.bylazar.gamepad.GamepadManager;
//import com.bylazar.gamepad.PanelsGamepad;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import java.util.List;
import java.util.ArrayList;
import java.util.Locale;
import java.util.Map;
import java.util.HashMap;
import java.lang.Math;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;


import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


//@TeleOp(name = "CamLockTest")
public class CamLockTest extends LinearOpMode {

    private Follower follower;


    private final Robot robot = Robot.getInstance();

    private static final Pose START_POSE = new Pose(80, 9, Math.toRadians(90.0));
    public static double TURRET_KP = 1612.8/(2 * Math.PI);
    public static double TURRET_MAX_POWER = 1.0;

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(START_POSE);

        telemetry.update();
        robot.init(hardwareMap);
        waitForStart();

        follower.startTeleOpDrive();
        while (opModeIsActive()) {
            follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, false);
            follower.update();

//            Pose robotPose = follower.getPose();
//
//            double robotX = robotPose.getX();      // inch
//            double robotY = robotPose.getY();      // inch
//            double heading = robotPose.getHeading(); // rad
//
//            double goalX = 130;
//            double goalY = 135;
//
//            double xDiff = goalX - robotX;
//            double yDiff = goalY - robotY;
//            double hypot = Math.hypot(xDiff, yDiff);
//            double angleToTarget = Math.atan2(yDiff,xDiff); // rad
//            double turretError = angleToTarget - heading;
//            while (turretError > (Math.PI + 0.25 * Math.PI)) turretError -= 2 * Math.PI;
//            while (turretError < (-Math.PI - 0.25 * Math.PI)) turretError += 2 * Math.PI;
////            double turretErrorDeg = Math.toDegrees(turretError);
////            turretError = turretError + Math.PI / 4;
//            robot.turretMotor.motorEx.setTargetPosition((int) (turretError * TURRET_KP));
//            robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//            robot.turretMotor.motorEx.setPower(1.0f);

            Pose robotPose = follower.getPose();

            double robotX = robotPose.getX();      // inch
            double robotY = robotPose.getY();      // inch
            double heading = robotPose.getHeading(); // rad


            double xDiff = robot.fromRed(MConstants.GOAL_POS).getX() - robotX;
            double yDiff = robot.fromRed(MConstants.GOAL_POS).getY() - robotY;
            double hypot = Math.hypot(xDiff, yDiff);
            double angleToTarget = Math.atan2(yDiff,xDiff); // rad
            double turretError = angleToTarget - heading;
            while (turretError > (Math.PI + 0.25 * Math.PI)) turretError -= 2 * Math.PI;
            while (turretError < (-Math.PI - 0.25 * Math.PI)) turretError += 2 * Math.PI;
//            double turretErrorDeg = Math.toDegrees(turretError);

            robot.turretMotor.setTargetPosition((int) (turretError * MConstants.TURRET_KP));
            robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.turretMotor.motorEx.setPower(1.0f);

            telemetry.addData("Pos X", "%.2f", robotX);
            telemetry.addData("Pos Y ", "%.2f", robotY);
            telemetry.addData("Heading", "%.2f", Math.toDegrees(heading));
            telemetry.addData("xDiff", "%.2f", xDiff);
            telemetry.addData("yDiff","%.2f",yDiff);
            telemetry.addData("hypot", hypot);
            telemetry.addData("Angle to Tar", "%.2f", Math.toDegrees(angleToTarget));
            telemetry.addData("Turret Error", "%.2f", Math.toDegrees(turretError));

            telemetry.update();


        }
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
