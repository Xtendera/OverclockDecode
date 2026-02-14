package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.hardware.SensorRevColorV3;
import com.seattlesolvers.solverslib.hardware.SensorRevTOFDistance;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;

@TeleOp(name = "Sensor Test", group = "Tests")
public class SensorTest extends OpMode {
    public SensorRevTOFDistance sensorIntake;
    public SensorRevColorV3 sensorMid;
    public SensorRevColorV3 sensorFlipper;

    @Override
    public void init() {
        sensorIntake = new SensorRevTOFDistance(hardwareMap, "sensor1");
        sensorMid = new SensorRevColorV3(hardwareMap, "sensor2");
        sensorFlipper = new SensorRevColorV3(hardwareMap, "sensor3");
    }

    @Override
    public void loop() {
        telemetry.addData("Constants Pos", MConstants.robotPos);
        telemetry.addData("Sensor Gate", "Red:" + sensorFlipper.getARGB()[0] + " Green: " + sensorFlipper.getARGB()[1] + " Blue: " + sensorFlipper.getARGB()[2]);
        telemetry.addData("Sensor Gate Light", sensorFlipper.getColorSensor().getLightDetected());
        telemetry.addData("Sensor Gate Distance", sensorFlipper.getColorSensor().getDistance(DistanceUnit.INCH));
        telemetry.addData("Sensor Mid", "Red:" + sensorMid.getARGB()[0] + " Green: " + sensorMid.getARGB()[1] + " Blue: " + sensorMid.getARGB()[2]);
        telemetry.addData("Sensor Mid Light", sensorMid.getColorSensor().getLightDetected());
        telemetry.addData("Sensor Mid Distance", sensorMid.getColorSensor().getDistance(DistanceUnit.INCH));
        telemetry.addData("Distance Intake", sensorIntake.getDistance(DistanceUnit.INCH));
        telemetry.update();
    }
}
