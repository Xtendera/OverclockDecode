package org.firstinspires.ftc.teamcode.overclock.globals;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.overclock.subsystems.Intake;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Shooter;

public class Robot extends com.seattlesolvers.solverslib.command.Robot {
    private static final Robot instance = new Robot();
    public static Robot getInstance() {
        return instance;
    }

    public MotorEx FRmotor;
    public MotorEx FLmotor;
    public MotorEx BLmotor;
    public MotorEx BRmotor;

    // Shooter
    public MotorEx shooterMotor;
    public Shooter shooter;

    // Intake
    public MotorEx intakeMotor;

    private CRServo indexServo1;
    private CRServo indexServo2;
    public CRServoGroup indexServos;
    public Intake intake;

    // Flipper
    public ServoEx flipperServo;

    public void init(HardwareMap hwMap) {
        FRmotor = new MotorEx(hwMap, "frontRight").setCachingTolerance(0.01);
        FLmotor = new MotorEx(hwMap, "frontLeft").setCachingTolerance(0.01);
        BLmotor = new MotorEx(hwMap, "backLeft").setCachingTolerance(0.01);
        BRmotor = new MotorEx(hwMap, "backRight").setCachingTolerance(0.01);

        FRmotor.setRunMode(Motor.RunMode.RawPower);
        FLmotor.setRunMode(Motor.RunMode.RawPower);
        BLmotor.setRunMode(Motor.RunMode.RawPower);
        BRmotor.setRunMode(Motor.RunMode.RawPower);

        shooterMotor = new MotorEx(hwMap, "shooter"); // .setCachingTolerance(0.01f);
        shooterMotor.setRunMode(Motor.RunMode.VelocityControl);
//        shooterMotor.setRunMode(Motor.RunMode.RawPower);
//        shooterMotor.setVeloCoefficients(0.0079f, 0.0056f, 0.0f);
        shooterMotor.setFeedforwardCoefficients(0.0079f, 0.0056f);
        shooter = new Shooter();

        intakeMotor = new MotorEx(hwMap, "intake").setCachingTolerance(0.01f);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
        intakeMotor.setInverted(true);

        indexServo1 = new CRServo(hwMap, "index1");
        indexServo2 = new CRServo(hwMap, "index2");
        indexServos = new CRServoGroup(indexServo1, indexServo2);
        indexServos.setInverted(true);

        intake = new Intake();

        flipperServo = new ServoEx(hwMap, "flipper");
    }
}
