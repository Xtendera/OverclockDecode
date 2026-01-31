package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.infinite;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.TeamSelection;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Autonomous
public class CloseGateInf extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    SequentialCommandGroup autoSequence;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private final Pose startPose = new Pose(126, 120, Math.toRadians(37));
    private final Pose shootPreloadPose = new Pose(100, 93, Math.toRadians(20));

    private final Pose loadMidControl1Pose = new Pose(80, 54);
    private final Pose loadMidPose = new Pose(129, 57, Math.toRadians(0));

    private final Pose shootMidControl1Pose = new Pose(92, 60);

    private final Pose shootPose = new Pose(92, 83, Math.toRadians(0));
    private PathChain shootPreload, loadMid, shootMid;
    public void buildPaths() {
        shootPreload = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPreloadPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPreloadPose.getHeading())
                .build();
        loadMid = follower.pathBuilder()
                .addPath(new BezierCurve(shootPreloadPose, loadMidControl1Pose, loadMidPose))
                .setLinearHeadingInterpolation(shootPreloadPose.getHeading(), loadMidPose.getHeading())
                .build();

        shootMid = follower.pathBuilder()
                .addPath(new BezierCurve(loadMidPose, shootMidControl1Pose, shootPose))
                .setLinearHeadingInterpolation(loadMidPose.getHeading(), shootPose.getHeading())
                .build();
    }

    public void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));
        MConstants.robotPos = robot.fromRed(startPose);

        autoSequence = new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootPreload),
                        FuncCommands.shootThreeRapid(follower, robot)
                ),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, loadMid),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootMid),
                FuncCommands.shootThreeRapid(follower, robot)
        );
    }

    @Override
    public void initialize_loop() {
        if (TeamSelection.showTeamSelection(gamepad1, telemetry, isInit)) {
            isInit = true;
            initialize_selected();
            MConstants.robotPos = startPose;
        }
    }

    @Override
    public void run() {
        super.run();
        if (Robot.isDisabled) {
            Robot.enable();
            schedule(autoSequence);
        }

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        MConstants.robotPos = follower.getPose();
        robot.shooter.update(MConstants.robotPos, follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
}
