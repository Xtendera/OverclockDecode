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
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.RepeatCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(group = "AAA")
public class CloseCloseGate18 extends CommandOpMode {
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

    private final Pose shootPose = new Pose(90, 83, Math.toRadians(37));
    private final Pose shootLeavePose = new Pose(90, 108);

    private final Pose loadMidControl1Pose = new Pose(109, 62);
    private final Pose loadMidPose = new Pose(132, 59);

    private final Pose openGateControl1Pose = new Pose(97, 63.6);
    private final Pose openGatePose = new Pose(131, 58.5, Math.toRadians(37));
    private final Pose loadGatePose = new Pose(133.5, 55, Math.toRadians(55));

    private final Pose loadGoalPose = new Pose(125, 83);


    private final Pose loadParkControl1Pose = new Pose(104.7, 35);
    private final Pose loadParkPose = new Pose(131, 35.5);

    private PathChain shootPreload, loadMid, shootMid, openGate, loadGate, shootGate, loadGoal, shootGoal, loadPark, shootPark;
    public void buildPaths() {
        shootPreload = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(startPose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();

        loadMid = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(loadMidControl1Pose), robot.fromRed(loadMidPose)))
                .setTangentHeadingInterpolation()
                .build();

        shootMid = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(loadMidPose), robot.fromRed(shootPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        openGate = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(openGateControl1Pose), robot.fromRed(openGatePose)))
                .setLinearHeadingInterpolation(robot.degreesFromRed(-31.0d), robot.fromRed(openGatePose).getHeading())
                .build();

        loadGate = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(openGatePose), robot.fromRed(loadGatePose)))
                .setLinearHeadingInterpolation(robot.fromRed(openGatePose).getHeading(), robot.fromRed(loadGatePose).getHeading())
                .build();

        shootGate = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(loadGatePose), robot.fromRed(openGateControl1Pose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadGatePose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();

        loadGoal = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shootPose), robot.fromRed(loadGoalPose)))
                .setTangentHeadingInterpolation()
                .build();

        shootGoal = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(loadGoalPose), robot.fromRed(shootPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        loadPark = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(loadParkControl1Pose), robot.fromRed(loadParkPose)))
                .setTangentHeadingInterpolation()
                .build();

        shootPark = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(loadParkPose), robot.fromRed(shootLeavePose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();
    }

    SequentialCommandGroup autoSequence;

    public void initialize_selected() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.AUTO;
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
                    robot.shooter.setSetChain(shootPreload);
                }),
                // -------- SHOOT PRELOAD --------
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootPreload),
                        FuncCommands.shootThreeRapid(follower, robot)
                ),
                // -------- LOAD AND SHOOT MID --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootMid)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadMid),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
//                new InstantCommand(() -> robot.intake.stopIntake()),

                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootMid),
                        new SequentialCommandGroup(
                                new WaitCommand(200),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                FuncCommands.shootThreeRapidU(follower, robot),
                // -------- LOAD AND SHOOT GATE --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootGate)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, openGate),
                                new WaitCommand(100),
                                new FollowPathCommand(follower, loadGate),
                                new ParallelRaceGroup(
                                    new WaitCommand(500),
                                    new WaitUntilCommand(() -> robot.intake.isFull())
                                ),
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, shootGate),
                                        new SequentialCommandGroup(
                                                new WaitCommand(200),
                                                new InstantCommand(() -> robot.intake.stopIntake())
                                        )
                                )
                        ),
                        new RepeatCommand(
                                new InstantCommand(() -> {
                                    if (robot.intake.isFull()) {
                                        robot.intake.stopIntake();
                                    }
                                })
                        )
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),

                FuncCommands.shootThreeRapidU(follower, robot),
                // -------- LOAD AND SHOOT GATE 2 --------
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, openGate),
                                new WaitCommand(100),
                                new FollowPathCommand(follower, loadGate),
                                new ParallelRaceGroup(
                                        new WaitCommand(500),
                                        new WaitUntilCommand(() -> robot.intake.isFull())
                                ),
//                                new FollowPathCommand(follower, shootGate)
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, shootGate),
                                        new SequentialCommandGroup(
                                                new WaitCommand(200),
                                                new InstantCommand(() -> robot.intake.stopIntake())
                                        )
                                )
                        ),
                        new RepeatCommand(
                                new InstantCommand(() -> {
                                    if (robot.intake.isFull()) {
                                        robot.intake.stopIntake();
                                    }
                                })
                        )
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),

                FuncCommands.shootThreeRapid(follower, robot),
                // -------- LOAD AND SHOOT GOAL --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootGoal)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadGoal),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
//                new InstantCommand(() -> robot.intake.stopIntake()),

                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootGoal),
                        new SequentialCommandGroup(
                                new WaitCommand(200),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                FuncCommands.shootThreeRapid(follower, robot),
                // -------- LOAD AND SHOOT PARK --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootPark)),
                new InstantCommand(() -> robot.shooter.enableAutomatic()),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadPark),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
//                new InstantCommand(() -> robot.intake.stopIntake()),

                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootPark),
                        new SequentialCommandGroup(
                                new WaitCommand(200),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                FuncCommands.shootThreeRapid(follower, robot)
        );
    }

    @Override
    public void initialize_loop() {
        if (isInit) {
            telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
            telemetry.update();
            return;
        }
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

//    @Override
//    public void end() {
//        if (!Robot.isDisabled) {
//            MConstants.robotPos = follower.getPose().copy();
//        }
//    }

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
        Pose currPose = follower.getPose().copy();
        if (!robot.thres(currPose.getX(), 0, 0.5) && !robot.thres(currPose.getY(), 0, 0.5)) {
            MConstants.robotPos = currPose;
        }

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), false);

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.update();
    }
}
