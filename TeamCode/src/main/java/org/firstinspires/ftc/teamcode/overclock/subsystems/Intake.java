package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Intake extends SubsystemBase {
    private final Robot robot = Robot.getInstance();
    private long nextUpdateTime = 0;
    private boolean sense1Cache = false;
    private boolean sense2Cache = false;
    private boolean sense3Cache = false;

    private int[] sense3Val;

    public void setIntakeMotorPower(Double power) {
        robot.intakeMotor.set(power);
    }

    public boolean isSense1() {
        return sense1Cache;
    }

    public boolean isSense2() {
        return sense2Cache;
    }

    public boolean isSense3() {
        return sense3Cache;
    }

    public int[] getSense3() {
        return sense3Val;
    }

    @Override
    public void periodic() {
        if (System.currentTimeMillis() >= nextUpdateTime) {
            nextUpdateTime = System.currentTimeMillis() + 160;

//            int SENSOR_FLIPPER_GREEN_THRES = 75;
//            int SENSOR_FLIPPER_BLUE_THRES = 75; // < 1.9f
//
//            int SENSOR_MID_GREEN_THRES = 105; // < 1.7f
//            int SENSOR_MID_BLUE_THRES = 105;

            // 0 = Alpha, 1 = Red, 2 = Green, 3 = Blue
            int[] colorsFlipper = robot.sensorFlipper.getARGB();
//            sense3Cache = colorsFlipper[2] >= SENSOR_FLIPPER_GREEN_THRES || colorsFlipper[3] >= SENSOR_FLIPPER_BLUE_THRES;
//            double distanceFlipper = robot.sensorFlipper.distance(DistanceUnit.INCH);
//            sense3Cache = distanceFlipper < MConstants.GATE_SENSOR_THRES;
            sense3Cache = colorsFlipper[3] > MConstants.GATE_BLUE_THRESH;

            sense3Val = colorsFlipper;

            if (sense3Cache) {
                int[] colorsMid = robot.sensorMid.getARGB();
//                sense2Cache = colorsMid[2] >= SENSOR_MID_GREEN_THRES || colorsMid[3] >= SENSOR_MID_BLUE_THRES;

//                double distanceMid = robot.sensorMid.distance(DistanceUnit.INCH);
//                sense2Cache = distanceMid < MConstants.MID_SENSOR_THRES;
                sense2Cache = colorsMid[3] > MConstants.MID_BLUE_THRESH;
            }

            if (sense3Cache && sense2Cache) {
                double distance = robot.sensorIntake.getDistance(DistanceUnit.INCH);
                sense1Cache = distance < MConstants.INTAKE_SENSOR_THRESH;
            }

            robot.pixel.update();
        }
    }

    public boolean isFull() {
        return isSense1() && isSense2() && isSense3();
    }

    public void forceIntakePower(Double power) {
        if (power != 0.0f) {
            robot.intakeMotor.set(power);
        } else {
            robot.intakeMotor.stopMotor();
        }
    }

    public void setIntakePower(Double power) {
        if (power <= 0.0d) {
            if (power != 0.0f) {
                robot.intakeMotor.set(power);
            } else {
                robot.intakeMotor.stopMotor();
            }
            return;
        }

        if (isSense3() && isSense2()) {
            if (isSense1()) {
//                robot.indexMotor.set(power)
                robot.intakeMotor.stopMotor();
            } else {
                robot.intakeMotor.set(power);
            }
        } else {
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
