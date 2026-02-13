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
            nextUpdateTime = System.currentTimeMillis() + 160;

            int SENSOR_FLIPPER_GREEN_THRES = 75;
            int SENSOR_FLIPPER_BLUE_THRES = 75;

            int SENSOR_MID_GREEN_THRES = 105;
            int SENSOR_MID_BLUE_THRES = 105;

            // 0 = Alpha, 1 = Red, 2 = Green, 3 = Blue
            int[] colorsFlipper = robot.sensorFlipper.getARGB();

            sense3Cache = colorsFlipper[2] >= SENSOR_FLIPPER_GREEN_THRES || colorsFlipper[3] >= SENSOR_FLIPPER_BLUE_THRES;

//            if (sense3Cache) {
                int[] colorsMid = robot.sensorMid.getARGB();
                sense2Cache = colorsMid[2] >= SENSOR_MID_GREEN_THRES || colorsMid[3] >= SENSOR_MID_BLUE_THRES;
//            }

//            if (sense3Cache && sense2Cache) {
//                int[] colorsIntake = robot.sensorIntake.getARGB();
//                sense1Cache = colorsIntake[2] >= 125 || colorsIntake[3] >= 125;
                double distance = robot.sensorIntake.getDistance(DistanceUnit.INCH);
                sense1Cache = distance < 4.2d;
//            }

            robot.pixel.update();
        }
    }

    public boolean isFull() {
        return isSense1() && isSense2() && isSense3();
    }

    public void forceIntakePower(Double power) {
        if (power != 0.0f) {
            robot.intakeMotor.set(power);
            robot.indexMotor.set(power);
        } else {
            robot.intakeMotor.stopMotor();
            robot.indexMotor.stopMotor();
        }
    }

    public void setIntakePower(Double power) {
        if (power <= 0.0d) {
            robot.indexMotor.set(power);
            if (power != 0.0f) {
                robot.intakeMotor.set(power);
            } else {
                robot.intakeMotor.stopMotor();
            }
            return;
        }

//        robot.intakeMotor.set(power);

//        if (isSense3() || robot.shooter.isHolding) {
//            robot.indexServo2.set(0.0f);
//            if (isSense2()) {
//                robot.indexServo1.set(0.0f);
//                if (isSense1()) {
//                    robot.intakeMotor.stopMotor();
//                } else {
//                    robot.intakeMotor.set(power);
//                }
//            } else {
//                robot.indexServo1.set(power);
//                robot.intakeMotor.set(power);
//            }
//        } else {
//            robot.indexServo1.set(power);
//            robot.indexServo2.set(power);
//            robot.intakeMotor.set(power);
//        }

        if (isSense3() && isSense2()) {
            robot.indexMotor.stopMotor();
            if (isSense1()) {
//                robot.indexMotor.set(power)
                robot.intakeMotor.stopMotor();
            } else {
                robot.intakeMotor.set(power);
            }
        } else {
            robot.intakeMotor.set(power);
            robot.indexMotor.set(power);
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
        robot.indexMotor.stopMotor();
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
