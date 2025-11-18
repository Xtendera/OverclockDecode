package org.firstinspires.ftc.teamcode.overclock.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class SolverFarPushDunk3 extends CommandOpMode {
    public boolean isInit = false;

    private boolean isThird = false;
    private boolean isSixth = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose strafePose = new Pose(95, 9, Math.toRadians(90));
    private final Pose dunkPose = new Pose(91, 109, Math.toRadians(34));
    private final Pose preLoadPose = new Pose(99, 83, Math.toRadians(0));
    private final Pose postLoadPose = new Pose(125, 83, Math.toRadians(0));

    private PathChain strafe, dunk, dunkToLoad, load;
    public void buildPaths() {
        strafe = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(strafePose)))
                .setConstantHeadingInterpolation(robot.fromRed(strafePose).getHeading())
                .build();
        dunk = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(strafePose), robot.fromRed(dunkPose)))
                .setLinearHeadingInterpolation(robot.fromRed(strafePose).getHeading(), robot.fromRed(dunkPose).getHeading())
                .build();
        dunkToLoad = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(dunkPose), robot.fromRed(preLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(dunkPose).getHeading(), robot.fromRed(preLoadPose).getHeading())
                .build();
        load = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoadPose), robot.fromRed(postLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(preLoadPose).getHeading(), robot.fromRed(postLoadPose).getHeading())
                .build();
    }

    @Override
    public void initialize() {

    }

    public void initialize_selected() {
        robot.init(hardwareMap);


        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));

        robot.hoodServo.set(MConstants.DUNK_HOOD);

        SequentialCommandGroup autoSequence = new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, strafe),
                                new FollowPathCommand(follower, dunk)
                        ),
                        new ShooterCommand(robot.shooter, MConstants.DUNK_SHOOTER_TPS)
                )
        );

        schedule(autoSequence);
    }

    @Override
    public void initialize_loop() {
        if (isInit) return;
        telemetry.addLine("Select Your Alliance! (Press A to Confirm)");
        telemetry.addLine("==============");
        if (gamepad1.dpad_up) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.RED;
            MConstants.robotPos = robot.fromRed(startPose);
        } else if (gamepad1.dpad_down) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.BLUE;
            MConstants.robotPos = robot.fromRed(startPose);
        } else if (gamepad1.a) {
            telemetry.addData("Alliance", MConstants.ALLIANCE_COLOR);
            telemetry.update();
            isInit = true;
            initialize_selected();
            return;
        }

        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            telemetry.addLine("> Red");
            telemetry.addLine("Blue");
        } else if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.BLUE) {
            telemetry.addLine("Red");
            telemetry.addLine("> Blue");
        }
        telemetry.update();
    }

    @Override
    public void run() {
        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        MConstants.robotPos = follower.getPose();

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
}