package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Intake extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    public void setIntakeMotorPower(Double power) {
        robot.intakeMotor.set(power);
    }

    private long nextUpdateTime = 0;
    private boolean sense1Cache = false;
    private boolean sense2Cache = false;
    private boolean sense3Cache = false;

    public boolean isSense1() {
        return sense1Cache;
    }

    public boolean isSense2() {
        return sense2Cache;
    }

    public boolean isSense3() {
        return sense3Cache;
    }

    @Override
    public void periodic() {
        if (System.currentTimeMillis() >= nextUpdateTime) {
            nextUpdateTime = System.currentTimeMillis() + 333;
            sense1Cache = robot.sensor1.green() >= 125 || robot.sensor1.blue() >= 125;
            int SENSOR_GREEN_THRES = 150;
            int SENSOR_BLUE_THRES = 150;
            sense2Cache = robot.sensor2.green() >= SENSOR_GREEN_THRES || robot.sensor2.blue() >= SENSOR_BLUE_THRES;
            sense3Cache = robot.sensor3.green() >= SENSOR_GREEN_THRES || robot.sensor3.blue() >= SENSOR_BLUE_THRES;
            robot.pixel.update();
        }
    }

    public boolean isFull() {
        return isSense1() && isSense2() && isSense3();
    }

    public void forceIntakePower(Double power) {
        robot.indexServos.set(power);
        if (power != 0.0f) {
            robot.intakeMotor.set(power);
        } else {
            robot.intakeMotor.stopMotor();
        }
    }

    public void setIntakePower(Double power) {
        if (power <= 0.0d) {
            robot.indexServos.set(power);
            if (power != 0.0f) {
                robot.intakeMotor.set(power);
            } else {
                robot.intakeMotor.stopMotor();
            }
            return;
        }

//        robot.intakeMotor.set(power);

        if (isSense3() || robot.shooter.isHolding) {
            robot.indexServo2.set(0.0f);
            if (isSense2()) {
                robot.indexServo1.set(0.0f);
                if (isSense1()) {
                    robot.intakeMotor.stopMotor();
                } else {
                    robot.intakeMotor.set(power);
                }
            } else {
                robot.indexServo1.set(power);
                robot.intakeMotor.set(power);
            }
        } else {
            robot.indexServo1.set(power);
            robot.indexServo2.set(power);
            robot.intakeMotor.set(power);
        }
    }

//    public void setIntakePower(Double power) {
//        if (power == 0d) {
//            robot.intakeMotor.stopMotor();
//            return;
//        } else {
//            setIntakeMotorPower(power);
//        }
//        setIndexPower(power);
//    }

    public void stopIntake() {
        robot.intakeMotor.stopMotor();
        robot.indexServos.stopMotor();
    }

//    public void toggleIntake() {
//        if (!isEnabled) {
//            setIntakeMotorPower(MConstants.intakePower);
//            setIndexPower(MConstants.intakePower);
//            isEnabled = true;
//        } else {
//            robot.intakeMotor.stopMotor();
//            robot.indexServos.stopMotor();
//            isEnabled = false;
//        }
//    }
}
