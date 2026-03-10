package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.old;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathChain;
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
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Autonomous()
public class FarPushGate15 extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose strafePose = new Pose(95, 9, Math.toRadians(90));


    private final Pose shootPreloadPose = new Pose(89, 80, Math.toRadians(0));

    private final Pose loadMidControl1Pose = new Pose(86.8d, 58.7d);
    private final Pose loadMidPose = new Pose(127, 57, Math.toRadians(0));

    private final Pose shootMidControl1Pose = new Pose(92, 60);

    private final Pose shootPose = new Pose(92, 83, Math.toRadians(0));

    private final Pose shootLeavePose = new Pose(87, 108);

    private final Pose openGateControl1Pose = new Pose(97, 63.6);
    private final Pose openGatePose = new Pose(127, 60.0f, Math.toRadians(20));
    private final Pose loadGatePose = new Pose(129, 55, Math.toRadians(55));

    private final Pose goalLoadPose = new Pose(124, 85, Math.toRadians(0));

    private final Pose parkLoadControl1Pose = new Pose(78, 31.8);
    private final Pose parkLoadPose = new Pose(133, 37.5, Math.toRadians(0));

    private final Pose leavePose = new Pose(104, 64, Math.toRadians(90));

    private PathChain strafe, shootPreload, loadMid, shootMid, openGate, loadGate, shootGate, loadGoal, shootGoal, loadPark, shootPark;

    public void buildPaths() {
        strafe = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(strafePose)))
                .setLinearHeadingInterpolation(robot.fromRed(startPose).getHeading(), robot.fromRed(strafePose).getHeading())
                .build();
        shootPreload = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(strafePose), robot.fromRed(shootPreloadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(strafePose).getHeading(), robot.fromRed(shootPreloadPose).getHeading())
                .build();
        loadMid = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(strafePose), robot.fromRed(loadMidControl1Pose), robot.fromRed(loadMidPose)))
                .setTangentHeadingInterpolation()
                .build();

        shootMid = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(loadMidPose), robot.fromRed(shootMidControl1Pose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadMidPose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();

        openGate = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(openGateControl1Pose), robot.fromRed(openGatePose)))
                .setLinearHeadingInterpolation(robot.fromRed(shootPose).getHeading(), robot.fromRed(openGatePose).getHeading())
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
                .addPath(new BezierLine(robot.fromRed(shootPose), robot.fromRed(goalLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shootPose).getHeading(), robot.fromRed(goalLoadPose).getHeading())
                .build();
        shootGoal = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(goalLoadPose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(goalLoadPose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();

        loadPark = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(parkLoadControl1Pose), robot.fromRed(parkLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shootPose).getHeading(), robot.fromRed(parkLoadPose).getHeading())
                .build();
        shootPark = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(parkLoadPose), robot.fromRed(parkLoadControl1Pose), robot.fromRed(shootLeavePose)))
                .setLinearHeadingInterpolation(robot.fromRed(parkLoadPose).getHeading(), robot.fromRed(shootLeavePose).getHeading())
                .build();
    }

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    SequentialCommandGroup autoSequence;

    public void initialize_selected() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.AUTO;
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.turretMotor.setRunMode(Motor.RunMode.RawPower);
        robot.turretMotor.resetEncoder();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));
        MConstants.robotPos = robot.fromRed(startPose);

        robot.shooter.setGate(MConstants.GATE_CLOSE);
        robot.shooter.setKicker(0.0d);
        robot.intake.stopIntake();

        // MAIN AUTO SEQUENCE!!!!!!!
        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();
                    robot.shooter.setSetChain(strafe);
                }),
                new ParallelCommandGroup(
                    new FollowPathCommand(follower, strafe),
                    FuncCommands.shootThreeRapid(follower, robot)
                ),
                // -------- LOAD AND SHOOT MID --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootMid)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadMid),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootMid),
                FuncCommands.shootThreeRapidU(follower, robot),
                // ------------------------------------
                new InstantCommand(() -> robot.shooter.setSetChain(shootGate)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, openGate),
                                new WaitCommand(200),
                                new FollowPathCommand(follower, loadGate),
                                new WaitCommand(550),
                                new FollowPathCommand(follower, shootGate)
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
                // -------- LOAD AND SHOOT GOAL --------
                new InstantCommand(() -> robot.shooter.setSetChain(shootGoal)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadGoal),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGoal),
                FuncCommands.shootThreeRapidU(follower, robot),
                // ------------------------------------
                // -------- LOAD AND SHOOT PARK --------
//                new InstantCommand(() -> robot.shooter.setSetChain(shootPark)),
                new InstantCommand(() -> robot.shooter.enableAutomatic()),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadPark),
                        new WaitUntilCommand(() -> robot.intake.isFull())
                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootPark),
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
            schedule(autoSequence);
        }

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        CommandScheduler.getInstance().run();
        Pose currPose = follower.getPose().copy();
        if (!robot.thres(currPose.getX(), 0, 0.5) && !robot.thres(currPose.getY(), 0, 0.5)) {
            MConstants.robotPos = currPose;
        }

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), new Vector());

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.update();
    }
}