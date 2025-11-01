package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Shooter {
    public DcMotorEx shooterMotor;

    private double rpm = 0;
    public void setRPM(double rpm) {
        this.rpm = rpm;
        shooterMotor.setVelocity(rpm*360, AngleUnit.DEGREES);
    }

    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
    }
}
