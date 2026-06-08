package org.firstinspires.ftc.teamcode.overclock.globals;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.SensorRevColorV3;
import com.seattlesolvers.solverslib.hardware.SensorRevTOFDistance;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.overclock.hardware.AdafruitNeoPixel;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Pixel;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class Robot extends com.seattlesolvers.solverslib.command.Robot {
    private static final Robot instance = new Robot();
    public LaunchZoneDetector detector = new LaunchZoneDetector(18.0d, 16.0d);
    // Drivetrain motors
    public MotorEx FRmotor;
    public MotorEx FLmotor;
    public MotorEx BLmotor;
    public MotorEx BRmotor;
    // Shooter
    public MotorEx shooterMotor;
    public MotorEx shooterMotor2;
    public Shooter shooter;
    // Hood
    public ServoEx hoodServo;
    // Intake
    public MotorEx intakeMotor;
    // Turret Motor
    public MotorEx turretMotor;
    public Intake intake;
    public ServoEx ejector;
    // Ball Sensors
    public SensorRevTOFDistance sensorIntake;
    public SensorRevColorV3 sensorMid;
    public SensorRevColorV3 sensorFlipper;
    // LED Controllers
    public AdafruitNeoPixel pixelController;
    public Pixel pixel;
    // LimeLight and Swivel Servo
    public Limelight3A ll;
    public ServoEx swivel;
    public LimeLight limelight;
    // Gate and Kicker
    public CRServoEx kickerServo;
    public ServoEx gateServo;
//    public ServoEx tipperServo;

    public static Robot getInstance() {
        return instance;
    }

    public void init(HardwareMap hwMap) {

        FRmotor = new MotorEx(hwMap, "frontRight").setCachingTolerance(0.01);
        FLmotor = new MotorEx(hwMap, "frontLeft").setCachingTolerance(0.01);
        BLmotor = new MotorEx(hwMap, "backLeft").setCachingTolerance(0.01);
        BRmotor = new MotorEx(hwMap, "backRight").setCachingTolerance(0.01);

        turretMotor = new MotorEx(hwMap, "turret");
        turretMotor.setRunMode(Motor.RunMode.RawPower);
        turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        FRmotor.setRunMode(Motor.RunMode.RawPower);
        FLmotor.setRunMode(Motor.RunMode.RawPower);
        BLmotor.setRunMode(Motor.RunMode.RawPower);
        BRmotor.setRunMode(Motor.RunMode.RawPower);

        shooterMotor = new MotorEx(hwMap, "shooter");

        shooterMotor2 = new MotorEx(hwMap, "shooter2");
        shooterMotor2.setInverted(true);

        shooter = new Shooter();

        intakeMotor = new MotorEx(hwMap, "intake").setCachingTolerance(0.01f);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
        intakeMotor.setInverted(true);

        ejector = new ServoEx(hwMap, "ejector");

        sensorIntake = new SensorRevTOFDistance(hwMap, "sensor1");
        sensorMid = new SensorRevColorV3(hwMap, "sensor2");
        sensorFlipper = new SensorRevColorV3(hwMap, "sensor3");

        pixelController = hwMap.get(AdafruitNeoPixel.class, "pixel");
        pixelController.initialize(22, 3);
        pixelController.clearLeds();

        pixel = new Pixel();

        ll = hwMap.get(Limelight3A.class, "limelight");
        ll.start();

        swivel = new ServoEx(hwMap, "limelightServo");

        limelight = new LimeLight();

        // Set LEDs to alliance temporarily
        pixel.setColorAlliance();

        intake = new Intake();

        kickerServo = new CRServoEx(hwMap, "kicker");
        kickerServo.setInverted(true);

        gateServo = new ServoEx(hwMap, "gate");

        hoodServo = new ServoEx(hwMap, "hood");

        hoodServo.setInverted(true);

//        tipperServo = new ServoEx(hwMap, "tipper");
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
