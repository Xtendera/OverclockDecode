package org.firstinspires.ftc.teamcode.overclock.opmodes.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.hardware.SensorRevColorV3;
import com.seattlesolvers.solverslib.hardware.SensorRevTOFDistance;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;

@TeleOp(name = "Sensor Test", group = "Tests")
public class SensorTest extends OpMode {
    public SensorRevTOFDistance sensorIntake;
    public SensorRevColorV3 sensorMid;
    public SensorRevColorV3 sensorFlipper;

    Robot robot;

    @Override
    public void init() {
        sensorIntake = new SensorRevTOFDistance(hardwareMap, "sensor1");
        sensorMid = new SensorRevColorV3(hardwareMap, "sensor2");
        sensorFlipper = new SensorRevColorV3(hardwareMap, "sensor3");
        Robot.getInstance().init(hardwareMap);
        robot = Robot.getInstance();
    }

    @Override
    public void loop() {
        boolean sense1Cache = false;
        boolean sense2Cache = false;
        boolean sense3Cache = false;

        double distanceFlipper = robot.sensorFlipper.distance(DistanceUnit.INCH);
//        sense3Cache = distanceFlipper < MConstants.GATE_SENSOR_THRES;

        if (sense3Cache) {
//                int[] colorsMid = robot.sensorMid.getARGB();
//                sense2Cache = colorsMid[2] >= SENSOR_MID_GREEN_THRES || colorsMid[3] >= SENSOR_MID_BLUE_THRES;

            double distanceMid = robot.sensorMid.distance(DistanceUnit.INCH);
//            sense2Cache = distanceMid < MConstants.MID_SENSOR_THRES;
        }

        if (sense3Cache && sense2Cache) {
            double distance = robot.sensorIntake.getDistance(DistanceUnit.INCH);
            sense1Cache = distance < MConstants.INTAKE_SENSOR_THRES;
        }

        robot.pixel.update();

        telemetry.addData("Constants Pos", MConstants.robotPos);
        telemetry.addData("Sensor Gate", "Red:" + sensorFlipper.getARGB()[0] + " Green: " + sensorFlipper.getARGB()[1] + " Blue: " + sensorFlipper.getARGB()[2]);
        telemetry.addData("Sensor Gate Light", sensorFlipper.getColorSensor().getLightDetected());
        telemetry.addData("Sensor Gate Distance", sensorFlipper.getColorSensor().getDistance(DistanceUnit.INCH));
        telemetry.addData("Sensor Mid", "Red:" + sensorMid.getARGB()[0] + " Green: " + sensorMid.getARGB()[1] + " Blue: " + sensorMid.getARGB()[2]);
        telemetry.addData("Sensor Mid Light", sensorMid.getColorSensor().getLightDetected());
        telemetry.addData("Sensor Mid Distance", sensorMid.getColorSensor().getDistance(DistanceUnit.INCH));
        telemetry.addData("Distance Intake", sensorIntake.getDistance(DistanceUnit.INCH));
        telemetry.addLine();
//        telemetry.addData("Sense Gate")
        telemetry.update();
    }
}
