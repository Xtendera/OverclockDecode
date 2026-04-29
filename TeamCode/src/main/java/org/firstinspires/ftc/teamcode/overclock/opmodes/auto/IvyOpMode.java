package org.firstinspires.ftc.teamcode.overclock.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

abstract public class IvyOpMode extends OpMode {
    private final Robot robot = Robot.getInstance();
    private boolean isInit = false;

    public Pose startPose = new Pose();

    public Follower follower;

    public void buildPaths() {

    }

    public Command auto() {
        return sequential();
    }

    private void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.turretMotor.resetEncoder();

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.forceIntakePower(0.0d);

        follower = Constants.createFollower(hardwareMap);

        buildPaths();

        follower.setStartingPose(robot.fromRed(startPose));
        MConstants.robotPos = robot.fromRed(startPose);
    }

    @Override
    public void init_loop() {
        if (isInit) {
            telemetry.clear();
            telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
            telemetry.update();
        }
        telemetry.addLine("Select Your Alliance! (Press A to Confirm)");
        telemetry.addLine("==============");

        if (gamepad1.dpad_up) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.RED;
            MConstants.robotPos = robot.fromRed(startPose.copy()).copy();
        } else if (gamepad1.dpad_down) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.BLUE;
            MConstants.robotPos = robot.fromRed(startPose.copy()).copy();
        } else if (gamepad1.a) {
            telemetry.addData("Alliance", MConstants.ALLIANCE_COLOR);
            telemetry.update();
            isInit = true;
            initialize_selected();
            return;
        }

        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            telemetry.addLine("> Red");
            telemetry.addLine("  Blue");
        } else if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.BLUE) {
            telemetry.addLine("  Red");
            telemetry.addLine("> Blue");
        }
        telemetry.update();
    }

    @Override
    public void init() {

    }

    @Override
    public void start() {
        Scheduler.schedule(auto());
    }

    @Override
    public void loop() {
        follower.update();
        CommandScheduler.getInstance().run();

        Scheduler.execute();

        if (!follower.getPose().roughlyEquals(new Pose(), 0.5f)) {
            MConstants.robotPos = follower.getPose().copy();
        }

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), follower.getAcceleration());

        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
}
