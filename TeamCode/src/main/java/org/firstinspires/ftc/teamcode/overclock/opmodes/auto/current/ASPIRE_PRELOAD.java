package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.current;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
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
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.SolverCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class ASPIRE_PRELOAD extends CommandOpMode {
    private final Robot robot = Robot.getInstance();

    private final Pose startPose = new Pose(104, 64, Math.toRadians(270));

    private final Pose preload = new Pose(104,55, Math.toRadians(270));
    private final Pose intakeAlignPose = new Pose(102,  7.5, Math.toRadians(180));
    private final Pose intakeEnd1Pose = new Pose( 57,  7.5, Math.toRadians(180));
    private final Pose intakeAlign2Pose = new Pose(102, 14, Math.toRadians(180));
    private final Pose intakeEnd2Pose = new Pose( 57, 14, Math.toRadians(180));

    public boolean isInit = false;
    private SequentialCommandGroup autoSequence;
    private Follower follower;
    private Timer opmodeTimer;


    private PathChain preLoad, toAlign, intake1, returnToAlign, intake2, back;

    @Override
    public void initialize() {
        disable();
    }

    public void buildPaths() {
        toAlign = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(preload),
                        robot.fromRed(intakeAlignPose)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(preload).getHeading(),
                        robot.fromRed(intakeAlignPose).getHeading()
                )
                .addParametricCallback(0.0, () -> {
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    robot.shooter.enableAutomatic();
                })
                .build();


        preLoad = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(startPose),
                        robot.fromRed(preload)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(startPose).getHeading(),
                        robot.fromRed(preload).getHeading()
                )
                .addParametricCallback(0.0, () -> {
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    robot.shooter.enableAutomatic();
                })
                .build();

        intake1 = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(intakeAlignPose),
                        robot.fromRed(intakeEnd1Pose)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(intakeAlignPose).getHeading(),
                        robot.fromRed(intakeEnd1Pose).getHeading()
                )
                .addParametricCallback(0.0, () -> {
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    robot.shooter.enableAutomatic();
                })

//                .addParametricCallback(0.95, () ->
//                        robot.intake.stopIntake()
//                )
                .build();

        returnToAlign = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(intakeEnd1Pose),
                        robot.fromRed(intakeAlign2Pose)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(intakeEnd1Pose).getHeading(),
                        robot.fromRed(intakeAlign2Pose).getHeading()
                )
//                .setReversed()
                .build();

        intake2 = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(intakeAlign2Pose),
                        robot.fromRed(intakeEnd2Pose)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(intakeAlign2Pose).getHeading(),
                        robot.fromRed(intakeEnd2Pose).getHeading()
                )
                .addParametricCallback(0.0, () -> {
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    robot.shooter.enableAutomatic();
                })
                .addParametricCallback(0.95, () ->
                        robot.intake.stopIntake()

                )
                .build();


        back = follower.pathBuilder()
                .addPath(new BezierLine(
                        robot.fromRed(intakeEnd2Pose),
                        robot.fromRed(intakeAlign2Pose)
                ))
                .setLinearHeadingInterpolation(
                        robot.fromRed(intakeEnd2Pose).getHeading(),
                        robot.fromRed(intakeAlign2Pose).getHeading()
                )
                .addParametricCallback(0.0, () -> {
                    robot.shooter.setGate(MConstants.GATE_OPEN);
                    robot.shooter.setKicker(MConstants.KICKER_POWER);
                    robot.intake.setIntakePower(MConstants.INTAKE_POWER);
                    robot.shooter.enableAutomatic();
                })
                .addParametricCallback(0.95, () ->
                        robot.intake.stopIntake()

                )
                .build();
    }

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


        autoSequence = new SequentialCommandGroup(


                new InstantCommand(() -> follower.setMaxPower(0.35)),


                new SequentialCommandGroup(
                        new WaitCommand(2000),
                        new InstantCommand (() -> SolverCommands.shootThreeRapidU(follower,robot))
                ),
//                new InstantCommand (() -> SolverCommands.shootThreeRapidU(follower,robot)),
                new InstantCommand(() -> follower.followPath(preLoad, true)),
                new FollowPathCommand(follower, preLoad),

                new InstantCommand(() -> follower.setMaxPower(1)),
                new InstantCommand(() -> follower.followPath(toAlign, true)),
                new FollowPathCommand(follower, toAlign),

                new InstantCommand(() -> follower.setMaxPower(0.35)),
                new InstantCommand(() -> follower.followPath(intake1, true)),
                new FollowPathCommand(follower, intake1),

                new InstantCommand(() -> follower.setMaxPower(1)),
                new InstantCommand(() -> follower.followPath(returnToAlign, true)),
                new FollowPathCommand(follower, returnToAlign),

                new InstantCommand(() -> follower.setMaxPower(0.35)),
                new InstantCommand(() -> follower.followPath(intake2,true)),
                new FollowPathCommand(follower, intake2),

                new InstantCommand(() -> follower.setMaxPower(1)),
                new InstantCommand(() -> follower.followPath(back,true)),
                new FollowPathCommand(follower, back),



                new InstantCommand(() -> robot.intake.stopIntake())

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

    @Override
    public void run() {
        long currTime = System.currentTimeMillis();
        super.run();

        if (Robot.isDisabled) {
            Robot.enable();
            opmodeTimer.resetTimer();
            schedule(autoSequence);
        }

        follower.update();
        CommandScheduler.getInstance().run();

        Pose currPose = follower.getPose().copy();
        if (!robot.thres(currPose.getX(), 0, 0.5) && !robot.thres(currPose.getY(), 0, 0.5)) {
            MConstants.robotPos = currPose;
        }

        robot.shooter.update(
                follower.getPose(),
                follower.getVelocity().getXComponent(),
                follower.getVelocity().getYComponent()
        );

        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.addData("Shooter Target", robot.shooter.targetShooterVelocity);
        telemetry.update();
    }
}