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
import com.seattlesolvers.solverslib.command.RepeatCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.Drawing;
import org.firstinspires.ftc.teamcode.overclock.globals.LaunchZoneDetector;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.overclock.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(group = "AAA")
public class FarFarIronClassic extends CommandOpMode {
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

    private final Pose start = new Pose(97,12, Math.toRadians(45));
    private final Pose loadParkPose = new Pose(133, 35, Math.toRadians(0));
    private final Pose loadParkControlPoint1Pose = new Pose(99.0d, 23.0d);
    private final Pose loadParkControlPoint2Pose = new Pose(112.6d, 39.0d);

    private final Pose loadHumanPose = new Pose(134, 11, Math.toRadians(0));
    private final Pose loadHumanInfPose = new Pose(134, 36, Math.toRadians(0));

    private final Pose shootPose = new Pose(100, 11, Math.toRadians(0));
    private final Pose shoot2Pose = new Pose(95, 13, Math.toRadians(0));
    private final Pose endPose = new Pose(132, 12, Math.toRadians(90));

    private PathChain loadPark, loadHuman, loadGate, loadGate2, shootGate, shootGate2;

    public void buildPaths() {
        loadPark = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(start), robot.fromRed(loadParkControlPoint1Pose), robot.fromRed(loadParkControlPoint2Pose), robot.fromRed(loadParkPose)))
                .setLinearHeadingInterpolation(robot.fromRed(start).getHeading(), robot.fromRed(loadParkPose).getHeading())
                .addPath(new BezierLine(robot.fromRed(loadParkPose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadParkPose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();
//        shootPark = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadParkPose), robot.fromRed(shootPose)))
//                .setLinearHeadingInterpolation(robot.fromRed(loadParkPose).getHeading(), robot.fromRed(shootPose).getHeading())
//                .build();
        loadHuman = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shootPose), robot.fromRed(loadHumanPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shootPose).getHeading(), robot.fromRed(loadHumanPose).getHeading())
                .addPath(new BezierLine(robot.fromRed(loadHumanPose), robot.fromRed(shoot2Pose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanPose).getHeading(), robot.fromRed(shoot2Pose).getHeading())
                .build();
//        shootHuman = follower.pathBuilder()
//                .addPath(new BezierLine(robot.fromRed(loadHumanPose), robot.fromRed(shoot2Pose)))
//                .setLinearHeadingInterpolation(robot.fromRed(loadHumanPose).getHeading(), robot.fromRed(shoot2Pose).getHeading())
//                .build();
        loadGate = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shoot2Pose), robot.fromRed(loadHumanInfPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shoot2Pose).getHeading(), robot.fromRed(loadHumanInfPose).getHeading())
                .build();
        loadGate2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shoot2Pose), robot.fromRed(loadHumanPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shoot2Pose).getHeading(), robot.fromRed(loadHumanPose).getHeading())
                .build();
        shootGate = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(loadHumanInfPose), robot.fromRed(shoot2Pose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanInfPose).getHeading(), robot.fromRed(shoot2Pose).getHeading())
                .build();
        shootGate2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(loadHumanPose), robot.fromRed(shoot2Pose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanPose).getHeading(), robot.fromRed(shoot2Pose).getHeading())
                .build();

        currInf = loadGate;
    }

    public PathChain currInf;
//    int infState = 0;
    boolean infState = true;

    public void swapInfPath() {
        infState = !infState;
//        if (infState == 0) {
//            currInf = loadGate;
//            infState = 1;
//        } else {
//            currInf = loadGate2;
//            infState = 0;
//        }
    }

    public void initialize_selected() {
        MConstants.OP_MODE_TYPE = MConstants.OpModeType.AUTO;
        robot.init(hardwareMap);

        robot.limelight.switchState(LimeLight.LLStates.FIELD);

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

//        robot.shooter.enableAutomatic();

        robot.intake.stopIntake();

        opmodeTimer = new Timer();

        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();

                    robot.shooter.setSetPose(robot.fromRed(start));
                }),
                new ParallelCommandGroup(
                        FuncCommands.shootThreeRapidStart(follower, robot),
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.forceIntakePower(1.0d)),
                                new WaitCommand(600),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                // COLLECTING PARK ROW
//                new InstantCommand(() -> robot.shooter.setSetChain(shootPark)),
                new InstantCommand(() -> robot.shooter.setSetChain(loadPark)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
//                new ParallelRaceGroup(
                new FollowPathCommand(follower, loadPark),
//                        new WaitUntilCommand(() -> robot.intake.isFull())
//                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
//                new ParallelCommandGroup(
//                        new FollowPathCommand(follower, shootPark),
//                        new SequentialCommandGroup(
//                                new WaitCommand(200),
//                                new InstantCommand(() -> robot.intake.stopIntake())
//                        )
//                ),
                FuncCommands.shootThreeRapidU(follower, robot),
                // COLLECTING HP ROW
                new InstantCommand(() -> robot.shooter.setSetChain(loadHuman)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
//                new ParallelRaceGroup(
                        new FollowPathCommand(follower, loadHuman).withTimeout(2000),
//                        new WaitUntilCommand(() -> robot.intake.isFull())
//                ),
                new InstantCommand(() -> robot.intake.stopIntake()),
//                new ParallelCommandGroup(
//                        new FollowPathCommand(follower, shootHuman),
//                        new SequentialCommandGroup(
//                                new WaitCommand(200),
//                                new InstantCommand(() -> robot.intake.stopIntake())
//                        )
//                ),
                FuncCommands.shootThreeRapidU(follower, robot),
                new InstantCommand(() -> robot.shooter.setSetChain(shootGate)),
                new RepeatCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
//                                new ParallelRaceGroup(
                                        new InstantCommand(this::swapInfPath),
                                        new ConditionalCommand(
                                                new FollowPathCommand(follower, loadGate2),
                                                new FollowPathCommand(follower, loadGate),
                                                () -> infState
                                        ),
//                                        new WaitUntilCommand(() -> robot.intake.isFull())
//                                ),
                                new ParallelCommandGroup(
                                        new ConditionalCommand(
                                                new FollowPathCommand(follower, shootGate2),
                                                new FollowPathCommand(follower, shootGate),
                                                () -> infState
                                        ),
                                        new SequentialCommandGroup(
                                                new WaitCommand(200),
                                                new InstantCommand(() -> robot.intake.stopIntake())
                                        )
                                ),
//                                new InstantCommand(() -> robot.intake.stopIntake()),
                                FuncCommands.shootThreeRapidU(follower, robot)
                        ),
                        () -> opmodeTimer.getElapsedTimeSeconds() >= 29.0d //make 29 for leave in last 1s
                ),
                FuncCommands.closeGate(robot),
                new FollowPathCommand(follower, follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), robot.fromRed(endPose)))
                        .setLinearHeadingInterpolation(follower.getHeading(), robot.fromRed(endPose).getHeading())
                        .build())

        );
    }

    @Override
    public void initialize_loop() {
        Drawing.init();
        if (isInit) {
            telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
            telemetry.addData("Constants Pos", MConstants.robotPos);
            telemetry.update();
            return;
        }
        telemetry.addLine("Select Your Alliance! (Press A to2 Confirm)");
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

//    @Override
//    public void end() {
//        if (!Robot.isDisabled) {
//            MConstants.robotPos = follower.getPose().copy();
//        }
//    }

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


        Drawing.drawRobot(follower.getPose());
        if (follower.getCurrentPathChain() != null) {
            Drawing.drawPath(follower.getCurrentPathChain(), Drawing.historyLook);
        }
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
        telemetry.update();
    }
}
