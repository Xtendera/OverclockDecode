package org.firstinspires.ftc.teamcode.overclock.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.TeamSelection;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@TeleOp
public class SolversAutoTemplate extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private Timer opmodeTimer;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private final Pose startPose = new Pose(126, 120, Math.toRadians(37));

    public void buildPaths() {

    }

    SequentialCommandGroup autoSequence;

    public void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.turretMotor.resetEncoder();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));
        MConstants.robotPos = robot.fromRed(startPose);

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.forceIntakePower(0.0d);

        opmodeTimer = new Timer();

        // MAIN AUTO SEQUENCE!!!!!!!
        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();
                })
        );
    }

    @Override
    public void initialize_loop() {
        if (TeamSelection.showTeamSelection(gamepad1, telemetry, isInit)) {
            isInit = true;
            initialize_selected();
        }
    }

    @Override
    public void end() {
        MConstants.robotPos = follower.getPose().copy();
    }

    @Override
    public void run() {
        long currTime = System.currentTimeMillis();
        super.run();
        if (Robot.isDisabled) {
            Robot.enable();
            opmodeTimer.resetTimer();
            schedule(autoSequence);
        }

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        CommandScheduler.getInstance().run();

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), false);

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.update();
    }
}
