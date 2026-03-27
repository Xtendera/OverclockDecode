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

@Autonomous
public class ICE_CloseGateHP21 extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private Timer opmodeTimer;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private final Pose startPose = new Pose(130, 110, Math.toRadians(270));

    private final Pose shootPreloadPose = new Pose(85, 82, Math.toRadians(312));

    private final Pose loadMidPose = new Pose(128, 59);
    private final Pose loadMidControl1Pose = new Pose(103, 59.5);

    private final Pose shootMidPose = new Pose(93, 78);

    private final Pose loadGatePose = new Pose(134.5, 58, Math.toRadians(38));
    private final Pose loadGateControl1Pose = new Pose(117, 59.5);
    private final Pose shootGatePose = new Pose(93, 78);
    private final Pose shootGateControl1Pose = new Pose(110, 65);

    private final Pose loadFrontPose = new Pose(130, 84);
    private final Pose loadFrontControl1Pose = new Pose(107.5, 85);
    private final Pose shootFrontPose = new Pose(93, 78);

    private final Pose loadBackPose = new Pose(126, 35.5);
    private final Pose loadBackControl1Pose = new Pose(96, 37);
    private final Pose shootBackPose = new Pose(94, 14);

    private final Pose loadHpPose = new Pose(137, 14);
    private final Pose shootHpPose = new Pose(94, 14);

    private final Pose endPose = new Pose(100, 25, Math.toRadians(45));



    PathChain shootPreload, loadMid, shootMid, loadGate, shootGate, loadFront,  loadBack, loadHp;
    public void buildPaths() {
        shootPreload = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(shootPreloadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(startPose).getHeading(), robot.fromRed(shootPreloadPose).getHeading())
                .build();

        loadMid = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPreloadPose), robot.fromRed(loadMidControl1Pose), robot.fromRed(loadMidPose)))
                .setTangentHeadingInterpolation()
                .addPath(new BezierLine(robot.fromRed(loadMidPose), robot.fromRed(shootMidPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

//        shootMid = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadMidPose), robot.fromRed(shootMidPose)))
//                .setTangentHeadingInterpolation()
//                .setReversed()
//                .build();

        loadGate = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootMidPose), robot.fromRed(loadGateControl1Pose), robot.fromRed(loadGatePose)))
                .setLinearHeadingInterpolation(loadMid.getFinalHeadingGoal(), robot.fromRed(loadGatePose).getHeading())
                .build();

        shootGate = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(loadGatePose), robot.fromRed(shootGateControl1Pose), robot.fromRed(shootGatePose)))
                .setConstantHeadingInterpolation(robot.fromRed(loadGatePose).getHeading())
                .build();

        loadFront = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shootGatePose), robot.fromRed(loadFrontPose)))
                .setTangentHeadingInterpolation()
                .addPath(new BezierLine(robot.fromRed(loadFrontPose), robot.fromRed(shootFrontPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

//        shootFront = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadFrontPose), robot.fromRed(shootFrontPose)))
//                .setTangentHeadingInterpolation()
//                .setReversed()
//                .build();

        loadBack = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootFrontPose), robot.fromRed(loadBackControl1Pose), robot.fromRed(loadBackPose)))
                .setTangentHeadingInterpolation()
                .addPath(new BezierLine(robot.fromRed(loadBackPose), robot.fromRed(shootBackPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

//        shootBack = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadBackPose), robot.fromRed(shootBackPose)))
//                .setTangentHeadingInterpolation()
//                .setReversed()
//                .build();

        loadHp = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shootBackPose), robot.fromRed(loadHpPose)))
                .setTangentHeadingInterpolation()
                .addPath(new BezierLine(robot.fromRed(loadHpPose), robot.fromRed(shootHpPose)))
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

//        shootHp = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadHpPose), robot.fromRed(shootHpPose)))
//                .setTangentHeadingInterpolation()
//                .setReversed()
//                .build();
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
                    robot.shooter.setSetChain(shootPreload);
                }),

                // SHOOT PRELOAD
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, shootPreload),
                        FuncCommands.shootThreeRapid(follower, robot)
                ),

                // LOAD + SHOOT MID
                new InstantCommand(() -> robot.shooter.setSetChain(loadMid)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, loadMid),
                new InstantCommand(() -> robot.intake.stopIntake()),
//                new FollowPathCommand(follower, shootMid),
                FuncCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT GATE
                new InstantCommand(() -> robot.shooter.setSetChain(shootGate)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadGate),
                                new WaitCommand(1400)
                        ),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGate),
                FuncCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT FRONT
                new InstantCommand(() -> robot.shooter.setSetChain(loadFront)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, loadFront),
                new InstantCommand(() -> robot.intake.stopIntake()),
                FuncCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT GATE 2
                new InstantCommand(() -> robot.shooter.setSetChain(shootGate)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadGate),
                                new WaitCommand(1400)
                        ),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGate),
                FuncCommands.shootThreeRapidU(follower, robot),

                new RepeatCommand(
                        new SequentialCommandGroup(
                                // LOAD + SHOOT BACK
                                new InstantCommand(() -> robot.shooter.setSetChain(loadBack)),
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                                new FollowPathCommand(follower, loadBack),
                                new InstantCommand(() -> robot.intake.stopIntake()),
//                                new FollowPathCommand(follower, shootBack),
                                FuncCommands.shootThreeRapidU(follower, robot),

                                // LOAD + SHOOT HP
                                new InstantCommand(() -> robot.shooter.setSetChain(loadHp)),
                                new InstantCommand(() -> robot.shooter.enableAutomatic()),
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                                new FollowPathCommand(follower, loadHp),
                                new InstantCommand(() -> robot.intake.stopIntake()),
//                                new FollowPathCommand(follower, shootHp),
                                FuncCommands.shootThreeRapid(follower, robot)
                        ),
                        () -> opmodeTimer.getElapsedTimeSeconds() >= 299.0d
                ),
                FuncCommands.closeGate(robot),
                new InstantCommand(() -> follower.breakFollowing()),
                new FollowPathCommand(follower, follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), robot.fromRed(endPose)))
                        .setLinearHeadingInterpolation(follower.getHeading(), robot.fromRed(endPose).getHeading())
                        .build())
        );
    }

    @Override
    public void initialize_loop() {
        if (isInit) {
            telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
            telemetry.addData("Constants Pos", MConstants.robotPos);
            telemetry.update();
            return;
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
            telemetry.addLine("Blue");
        } else if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.BLUE) {
            telemetry.addLine("Red");
            telemetry.addLine("> Blue");
        }
        telemetry.update();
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
