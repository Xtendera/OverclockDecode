package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.current;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.RepeatCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class FarFarIron extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    SequentialCommandGroup autoSequence;

    private Timer opmodeTimer;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private final Pose start = new Pose(104,8, Math.toRadians(0));
    private final Pose preLoad1ControlPoint = new Pose(92, 25);
    private final Pose preLoad1 = new Pose(99, 36, Math.toRadians(0));
    private final Pose postLoad1 = new Pose(127, 34, Math.toRadians(0));
    private final Pose allTheWay = new Pose(133.0f, 8.0f, Math.toRadians(0));
    private final Pose backOut = new Pose(114.7, 10.7, Math.toRadians(0));
    private final Pose rake = new Pose(132, 15, Math.toRadians(13));

    private final Pose shoot3 = new Pose(96, 14, Math.toRadians(0));
    private final Pose end = new Pose(96, 30, Math.toRadians(270));

    private PathChain startToLoad1, load1, load1ToStart, startToLoad2, load2ToBackOut, backOutToRake, rakeToShoot2, shoot2ToEnd;

    public void buildPaths() {
        startToLoad1 = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(start), robot.fromRed(preLoad1ControlPoint), robot.fromRed(preLoad1)))
                .setConstantHeadingInterpolation(robot.fromRed(preLoad1).getHeading())
                .build();
        load1 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoad1), robot.fromRed(postLoad1)))
                .setConstantHeadingInterpolation(robot.fromRed(postLoad1).getHeading())
                .build();
        load1ToStart = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(postLoad1), robot.fromRed(shoot3)))
                .setConstantHeadingInterpolation(robot.fromRed(shoot3).getHeading())
                .build();

        startToLoad2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shoot3), robot.fromRed(allTheWay)))
                .setConstantHeadingInterpolation(robot.fromRed(allTheWay).getHeading())
                .build();

        load2ToBackOut = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(allTheWay), robot.fromRed(backOut)))
                .setLinearHeadingInterpolation(robot.fromRed(allTheWay).getHeading(), robot.fromRed(backOut).getHeading())
                .build();

        backOutToRake = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(backOut), robot.fromRed(rake)))
                .setLinearHeadingInterpolation(robot.fromRed(backOut).getHeading(), robot.fromRed(rake).getHeading())
                .build();

        rakeToShoot2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(allTheWay), robot.fromRed(shoot3)))
                .setLinearHeadingInterpolation(robot.fromRed(allTheWay).getHeading(), robot.fromRed(shoot3).getHeading())
                .build();

        shoot2ToEnd = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shoot3), robot.fromRed(end)))
                .setLinearHeadingInterpolation(robot.fromRed(shoot3).getHeading(), robot.fromRed(end).getHeading())
                .build();
    }

    public void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.turretMotor.setRunMode(Motor.RunMode.RawPower);
        robot.turretMotor.resetEncoder();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(start));
        MConstants.robotPos = robot.fromRed(start);

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.stopIntake();

        opmodeTimer = new Timer();

        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();
                }),
                FuncCommands.shootThreeFar(follower, robot),
                new FollowPathCommand(follower, startToLoad1),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new InstantCommand(() -> follower.setMaxPower(0.65f)),
                new FollowPathCommand(follower, load1),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new WaitCommand(200),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, load1ToStart),
                FuncCommands.shootThreeFar(follower, robot),
                new RepeatCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                                new ParallelRaceGroup(
                                        new FollowPathCommand(follower, startToLoad2).withTimeout(1200),
                                        new WaitUntilCommand(() -> robot.intake.isFull())
                                ),
                                new FollowPathCommand(follower, load2ToBackOut),
                                new FollowPathCommand(follower, backOutToRake),
                                new InstantCommand(() -> robot.intake.stopIntake()),
                                new FollowPathCommand(follower, rakeToShoot2),
                                FuncCommands.shootThreeFar(follower, robot)
                        ),
                        () -> opmodeTimer.getElapsedTimeSeconds() >= 28.0d
                ),
                new FollowPathCommand(follower, shoot2ToEnd)
        );
    }

    @Override
    public void initialize_loop() {
        if (isInit) return;
        telemetry.addLine("Select Your Alliance! (Press A to Confirm)");
        telemetry.addLine("==============");
        if (gamepad1.dpad_up) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.RED;
            MConstants.robotPos = robot.fromRed(start);
        } else if (gamepad1.dpad_down) {
            MConstants.ALLIANCE_COLOR = MConstants.AllianceColor.BLUE;
            MConstants.robotPos = robot.fromRed(start);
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
        super.run();
        if (Robot.isDisabled) {
            Robot.enable();
            schedule(autoSequence);
            opmodeTimer.resetTimer();
        }

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        MConstants.robotPos = follower.getPose();
        CommandScheduler.getInstance().run();

        robot.shooter.update(MConstants.robotPos, 0, 0);

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
}
