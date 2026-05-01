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
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.SolverCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Autonomous
public class FarPush18 extends CommandOpMode {
    private final Robot robot = Robot.getInstance();
    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose strafePose = new Pose(95, 9, Math.toRadians(90));
    private final Pose loadMidPose = new Pose(128, 59);
    private final Pose loadMidControl1Pose = new Pose(100, 58);
    private final Pose shootMidPose = new Pose(89, 75);
    private final Pose openGatePose = new Pose(129, 59, Math.toRadians(37));
    private final Pose loadGatePose = new Pose(129, 56, Math.toRadians(55));
    private final Pose shootGatePose = new Pose(89, 75);
    private final Pose loadBackPose = new Pose(126, 35);
    private final Pose loadBackControl1Pose = new Pose(94, 35.7);
    private final Pose shootBackPose = new Pose(94, 82.5);
    private final Pose loadFrontPose = new Pose(124, 82.5);
    private final Pose shootFrontPose = new Pose(87, 105);

    public PathChain Strafe;
    public PathChain LoadShootMid;
    public PathChain LoadShootGate;
    public PathChain LoadShootBack;
    public PathChain LoadShootFront;


    public boolean isInit = false;
    SequentialCommandGroup autoSequence;
    private Follower follower;
    private Timer opmodeTimer;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    public void buildPaths() {
        Strafe = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                robot.fromRed(startPose),
                                robot.fromRed(strafePose)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(robot.fromRed(strafePose).getHeading()))
                .build();

        LoadShootMid = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                robot.fromRed(strafePose),
                                robot.fromRed(loadMidControl1Pose),
                                robot.fromRed(loadMidPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                robot.fromRed(loadMidPose),
                                robot.fromRed(shootMidPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        LoadShootGate = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                robot.fromRed(shootMidPose),
                                robot.fromRed(openGatePose)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-22), robot.fromRed(openGatePose).getHeading())
                .addPath(
                        new BezierLine(
                                robot.fromRed(openGatePose),
                                robot.fromRed(loadGatePose)
                        )
                )
                .setLinearHeadingInterpolation(robot.fromRed(openGatePose).getHeading(), robot.fromRed(loadGatePose).getHeading())
                .addPath(
                        new BezierLine(
                                robot.fromRed(loadGatePose),
                                robot.fromRed(shootGatePose)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        LoadShootBack = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                robot.fromRed(shootGatePose),
                                robot.fromRed(loadBackControl1Pose),
                                robot.fromRed(loadBackPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                robot.fromRed(loadBackPose),
                                robot.fromRed(shootBackPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();

        LoadShootFront = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                robot.fromRed(shootBackPose),
                                robot.fromRed(loadFrontPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .addPath(
                        new BezierLine(
                                robot.fromRed(loadFrontPose),
                                robot.fromRed(shootFrontPose)
                        )
                )
                .setTangentHeadingInterpolation()
                .setReversed()
                .build();
    }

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

        robot.shooter.disableAutomatic();

//        robot.tipperServo.set(MConstants.TIPPER_CLOSED);

        opmodeTimer = new Timer();

        // MAIN AUTO SEQUENCE!!!!!!!
        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();
                    robot.shooter.setSetChain(Strafe);
                }),
                // STRAFE + SHOOT PRELOADS
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, Strafe),
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                                new WaitCommand(400),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                SolverCommands.shootThreeRapid(robot),

                // LOAD + SHOOT MID
                new InstantCommand(() -> robot.shooter.setSetChain(LoadShootMid)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, LoadShootMid),
                SolverCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT GATE
                new InstantCommand(() -> robot.shooter.setSetChain(LoadShootGate)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, LoadShootGate),
                SolverCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT GATE 2
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, LoadShootGate),
                SolverCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT BACK
                new InstantCommand(() -> robot.shooter.setSetChain(LoadShootBack)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, LoadShootBack),
                SolverCommands.shootThreeRapidU(follower, robot),

                // LOAD + SHOOT BACK
                new InstantCommand(() -> robot.shooter.setSetChain(LoadShootFront)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, LoadShootFront),
                SolverCommands.shootThreeRapidU(follower, robot)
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

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), follower.getAcceleration());

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.update();
    }
}
