package org.firstinspires.ftc.teamcode.overclock.globals;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.SensorDistance;
import com.seattlesolvers.solverslib.hardware.SensorRevColorV3;
import com.seattlesolvers.solverslib.hardware.SensorRevTOFDistance;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.overclock.hardware.AdafruitNeoPixel;
import org.firstinspires.ftc.teamcode.overclock.subsystems.AprilTag;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Drive;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Pixel;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class Robot extends com.seattlesolvers.solverslib.command.Robot {
    private static final Robot instance = new Robot();
    public static Robot getInstance() {
        return instance;
    }

    public LaunchZoneDetector detector = new LaunchZoneDetector(18.0d,16.0d);

    public Drive drive;

    public WebcamName camera;
    public AprilTag aprilTag;

    public MotorEx FRmotor;
    public MotorEx FLmotor;
    public MotorEx BLmotor;
    public MotorEx BRmotor;

    // Shooter
    public MotorEx shooterMotor;
    public Shooter shooter;

    // Intake
    public MotorEx intakeMotor;
    // turret motor
    public MotorEx turretMotor;

    public MotorEx indexMotor;
//    public CRServo indexServo2;
    public Intake intake;
    public SensorRevTOFDistance sensorIntake;
    public SensorRevColorV3 sensorMid;
    public SensorRevColorV3 sensorFlipper;

    public AdafruitNeoPixel pixelController;
    public Pixel pixel;

    // Flipper
    public CRServoEx kickerServo;
    public ServoEx gateServo;

    // The hood
    public ServoEx hoodServo;

    public void init(HardwareMap hwMap) {
        FRmotor = new MotorEx(hwMap, "frontRight").setCachingTolerance(0.01);
        FLmotor = new MotorEx(hwMap, "frontLeft").setCachingTolerance(0.01);
        BLmotor = new MotorEx(hwMap, "backLeft").setCachingTolerance(0.01);
        BRmotor = new MotorEx(hwMap, "backRight").setCachingTolerance(0.01);

        turretMotor = new MotorEx(hwMap, "turret");
//        turretMotor.setRunMode(Motor.RunMode.RawPower);
//        turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setRunMode(Motor.RunMode.PositionControl);
//        turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
//        turretMotor.setPositionCoefficient(0.05);
//        double kP = turretMotor.getPositionCoefficient();



        FRmotor.setRunMode(Motor.RunMode.RawPower);
        FLmotor.setRunMode(Motor.RunMode.RawPower);
        BLmotor.setRunMode(Motor.RunMode.RawPower);
        BRmotor.setRunMode(Motor.RunMode.RawPower);

        drive = new Drive();

        camera = hwMap.get(WebcamName.class, "Webcam 1");
        aprilTag = AprilTag.getInstance();

        shooterMotor = new MotorEx(hwMap, "shooter"); // .setCachingTolerance(0.01f);
//        shooterMotor.setRunMode(Motor.RunMode.RawPower);
//        shooterMotor.setRunMode(Motor.RunMode.RawPower);
//        shooterMotor.setVeloCoefficients(0.01f, 0.00f, 0.0f);
//        shooterMotor.setVeloCoefficients(0.00f, 0.00f, 0.0f);
//        shooterMotor.setFeedforwardCoefficients(0.0079f, 0.0056f);
//        shooterMotor.setFeedforwardCoefficients(0.035f, 0.42f, 40.93f);

        //shooterMotor.motorEx.setVelocityPIDFCoefficients(5.5f, 0.117f, 0.04f, 12.5f);
        shooter = new Shooter();

        intakeMotor = new MotorEx(hwMap, "intake").setCachingTolerance(0.01f);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
        intakeMotor.setInverted(true);

        indexMotor = new MotorEx(hwMap, "indexMotor");
        indexMotor.setInverted(true);

        sensorIntake = new SensorRevTOFDistance(hwMap, "sensor1");
        sensorMid = new SensorRevColorV3(hwMap, "sensor2");
        sensorFlipper = new SensorRevColorV3(hwMap, "sensor3");

        pixelController = hwMap.get(AdafruitNeoPixel.class, "pixel");
        pixelController.initialize(22, 3);
        pixelController.clearLeds();

        pixel = new Pixel();

        intake = new Intake();

        kickerServo = new CRServoEx(hwMap, "kicker");
        kickerServo.setInverted(true);

        gateServo = new ServoEx(hwMap, "gate");

        hoodServo = new ServoEx(hwMap, "hood");
    }

    public Pose fromRed(Pose pose) {
        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            return pose;
        }
        return pose.mirror();
    }

    public Double degreesFromRed(Double heading) {
        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            return heading;
        }
        return 180 - heading;
    }

    public boolean thres(Number source, Number target, Number threshold) {
        return Math.abs(source.doubleValue() - target.doubleValue()) <= threshold.doubleValue();
    }
}
