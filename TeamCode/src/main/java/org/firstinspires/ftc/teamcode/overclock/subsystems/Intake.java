package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

public class Intake extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    private boolean isEnabled = false;

    public void setIntakeMotorPower(Double power) {
        robot.intakeMotor.set(power);
    }

    public void setIndexPower(Double power) {
        robot.indexServos.set(power);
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
