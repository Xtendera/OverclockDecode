package org.firstinspires.ftc.teamcode.overclock.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.overclock.fsm.VariantMachine;
import org.firstinspires.ftc.teamcode.overclock.fsm.VariantMachineBuilder;

public class Intake {
    public DcMotorEx intakeMotor;

    public enum IntakeState {
        OFF,
        INTAKE,
        OUTTAKE
    }

    public VariantMachine machine;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        machine = new VariantMachineBuilder()
                .variant(IntakeState.OFF)
                .onEnter(() -> intakeMotor.setPower(0))
                .setDefault(true)
                .variant(IntakeState.INTAKE)
                .onEnter(() -> intakeMotor.setPower(1f))
                .variant(IntakeState.OUTTAKE)
                .onEnter(() -> intakeMotor.setPower(-1f))
                .build();
    }
}
