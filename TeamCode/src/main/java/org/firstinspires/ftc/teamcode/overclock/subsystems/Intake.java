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

    public void setIndexPower(Double power) {
        if (power <= 0.0d) {
            robot.indexServos.set(power);
            return;
        }

        if (robot.sensor3.getColorSensor().getLightDetected() > 0.05f) {
            robot.indexServo2.set(0.0f);
            if (robot.sensor2.getColorSensor().getLightDetected() > 0.05f) {
                robot.indexServo1.set(0.0f);
            } else {
                robot.indexServo1.set(power);
            }
        } else {
            robot.indexServo1.set(power);
            robot.indexServo2.set(power);
        }
    }

    public void setIntakePower(Double power) {
        if (power == 0d) {
            robot.intakeMotor.stopMotor();
            return;
        } else {
            setIntakeMotorPower(power);
        }
        setIndexPower(power);
    }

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
