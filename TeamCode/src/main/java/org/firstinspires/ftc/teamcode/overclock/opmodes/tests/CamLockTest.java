package org.firstinspires.ftc.teamcode.overclock.opmodes.tests;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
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


@TeleOp(name = "CamLockTest")
public class CamLockTest extends LinearOpMode {

    private MotorEx FRmotor, FLmotor, BLmotor, BRmotor;
    private MotorEx turretMotor;
    private Follower follower;

    private GoBildaPinpointDriver pinpoint;

    public static double RED_GOAL_X = 130;
    public static double RED_GOAL_Y = 135;

    public static double TURRET_TICKS_PER_DEGREE = (537.7 * 3.0) / 360.0;
    public static double TURRET_KP = 0.05;
    public static double TURRET_MAX_POWER = 1;

    private static final Pose START_POSE = new Pose(80, 7, 90);

    @Override
    public void runOpMode() {
        initHardware();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(START_POSE);

        telemetry.addLine("Initialized");
        telemetry.addLine("Red Goal: (" + RED_GOAL_X + ", " + RED_GOAL_Y + ")");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            follower.update();

            Pose robotPose = follower.getPose();
            double robotX = robotPose.getX();
            double robotY = robotPose.getY();
            double drivebaseHeading = robotPose.getHeading();

            double angleToGoal = calculateAngleToGoal(robotX, robotY);

            double turretTargetAngle = angleToGoal - drivebaseHeading;

            turretTargetAngle = normalizeAngle(turretTargetAngle);

            double turretTargetDegrees = Math.toDegrees(turretTargetAngle);

            double targetTicks = turretTargetDegrees * TURRET_TICKS_PER_DEGREE;

            turretMotor.setTargetPosition((int) targetTicks);

            double errorTicks = targetTicks - turretMotor.getCurrentPosition();
            double errorDegrees = errorTicks / TURRET_TICKS_PER_DEGREE;

            double distanceToGoal = Math.hypot(RED_GOAL_X - robotX, RED_GOAL_Y - robotY);

            telemetry.addData("Robot Position", "X: %.1f, Y: %.1f", robotX, robotY);
            telemetry.addData("Drivebase Heading", "%.1f°", Math.toDegrees(drivebaseHeading));
            telemetry.addData("Angle to Goal", "%.1f°", Math.toDegrees(angleToGoal));
            telemetry.addData("Turret Target", "%.1f°", turretTargetDegrees);
            telemetry.addData("Turret Current", "%.1f° (%d ticks)",
                    turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEGREE,
                    turretMotor.getCurrentPosition());
            telemetry.addData("Turret Error", "%.1f°", errorDegrees);
            telemetry.addData("Distance to Goal", "%.1f in", distanceToGoal);
            telemetry.addData("On Target", Math.abs(errorDegrees) < 2.0 ? "YES" : "NO");
            telemetry.update();
        }
    }

    private void initHardware() {
        FRmotor = new MotorEx(hardwareMap, "frontRight").setCachingTolerance(0.01);
        FLmotor = new MotorEx(hardwareMap, "frontLeft").setCachingTolerance(0.01);
        BLmotor = new MotorEx(hardwareMap, "backLeft").setCachingTolerance(0.01);
        BRmotor = new MotorEx(hardwareMap, "backRight").setCachingTolerance(0.01);

        FRmotor.setRunMode(MotorEx.RunMode.RawPower);
        FLmotor.setRunMode(MotorEx.RunMode.RawPower);
        BLmotor.setRunMode(MotorEx.RunMode.RawPower);
        BRmotor.setRunMode(MotorEx.RunMode.RawPower);

        turretMotor = new MotorEx(hardwareMap, "turretMotor");
        turretMotor.setRunMode(MotorEx.RunMode.PositionControl);
        turretMotor.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setPositionCoefficient(TURRET_KP);
        turretMotor.setPositionTolerance(10.0);

        turretMotor.resetEncoder();
    }

    /**@return */
    private double calculateAngleToGoal(double robotX, double robotY) {
        double deltaX = RED_GOAL_X - robotX;
        double deltaY = RED_GOAL_Y - robotY;
        return Math.atan2(deltaY, deltaX);
    }


    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}