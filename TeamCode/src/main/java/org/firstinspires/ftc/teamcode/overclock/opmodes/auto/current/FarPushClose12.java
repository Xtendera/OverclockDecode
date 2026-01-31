package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.current;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;

import org.firstinspires.ftc.teamcode.overclock.commands.RunIntakeCommand;
import org.firstinspires.ftc.teamcode.overclock.commands.ShooterVelocityCommand;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.FuncCommands;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.IntakeThreeCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class FarPushClose12 extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose strafePose = new Pose(95, 9, Math.toRadians(90));
    private final Pose preLoad1Pose = new Pose(99, 83, Math.toRadians(0));
    private final Pose postLoad1Pose = new Pose(122, 85, Math.toRadians(0));

    private final Pose preLoad2Pose = new Pose(99, 61.5, Math.toRadians(0));
    private final Pose postLoad2Pose = new Pose(127, 61.5, Math.toRadians(0));

    private final Pose preLoad3Pose = new Pose(99, 37.5, Math.toRadians(0));
    private final Pose postLoad3Pose = new Pose(127, 37.5, Math.toRadians(0));

    private final Pose freeThrowPose = new Pose(88, 80, Math.toRadians(0));

    private PathChain strafe, jumper, jumperToLoad1, load1, load1ToJumper, jumperToLoad2, load2, load2ToJumper, jumperToLoad3, load3, load3ToJumper;

    public void buildPaths() {
        strafe = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(strafePose)))
                .setConstantHeadingInterpolation(robot.fromRed(strafePose).getHeading())
                .build();
        jumper = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(strafePose), robot.fromRed(freeThrowPose)))
                .setLinearHeadingInterpolation(robot.fromRed(strafePose).getHeading(), robot.fromRed(freeThrowPose).getHeading())
                .build();
        jumperToLoad1 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(freeThrowPose), robot.fromRed(preLoad1Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(preLoad1Pose).getHeading())
                .build();
        load1 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoad1Pose), robot.fromRed(postLoad1Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(postLoad1Pose).getHeading())
                .build();
        load1ToJumper = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(postLoad1Pose), robot.fromRed(freeThrowPose)))
                .setConstantHeadingInterpolation(robot.fromRed(freeThrowPose).getHeading())
                .build();

        jumperToLoad2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(freeThrowPose), robot.fromRed(preLoad2Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(preLoad2Pose).getHeading())
                .build();
        load2 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoad2Pose), robot.fromRed(postLoad2Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(postLoad2Pose).getHeading())
                .build();
        load2ToJumper = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(postLoad2Pose), robot.fromRed(freeThrowPose)))
                .setConstantHeadingInterpolation(robot.fromRed(freeThrowPose).getHeading())
                .build();

        jumperToLoad3 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(freeThrowPose), robot.fromRed(preLoad3Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(preLoad3Pose).getHeading())
                .build();
        load3 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoad3Pose), robot.fromRed(postLoad3Pose)))
                .setConstantHeadingInterpolation(robot.fromRed(postLoad3Pose).getHeading())
                .build();

        load3ToJumper = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(postLoad3Pose), robot.fromRed(freeThrowPose)))
                .setConstantHeadingInterpolation(robot.fromRed(freeThrowPose).getHeading())
                .build();
    }

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private SequentialCommandGroup shoot() {
        return new SequentialCommandGroup(
//                new InstantCommand(() ->
//                    robot.shooter.setFlipper(MConstants.FLIPPER_UP)),
//                new WaitCommand(500),
//                new InstantCommand(() -> robot.shooter.setFlipper(MConstants.FLIPPER_DOWN))
        );
    }

    private SequentialCommandGroup intake() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new RunIntakeCommand(robot.intake, robot.shooter).withTimeout(500),
//                new WaitCommand(1000),
                new InstantCommand(() -> robot.intake.stopIntake())
        );
    }

    private SequentialCommandGroup shootThree() {
        return new SequentialCommandGroup(
                intake(),
                new WaitUntilCommand(() -> follower.getVelocity().getMagnitude() <= 6.0f),
                new WaitUntilCommand(() -> robot.thres(robot.turretMotor.getCurrentPosition(), robot.turretMotor.getCurrentPosition(), 20)),
                new ShooterVelocityCommand(robot.shooter),
                shoot(),
                intake(),
                new ShooterVelocityCommand(robot.shooter),
                shoot(),
                intake(),
                new ShooterVelocityCommand(robot.shooter),
                shoot()
        );
    }
    SequentialCommandGroup autoSequence;

    public void initialize_selected() {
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
        robot.intake.forceIntakePower(0.0d);

        // MAIN AUTO SEQUENCE!!!!!!!
        autoSequence = new SequentialCommandGroup(
                new FollowPathCommand(follower, strafe),
                new FollowPathCommand(follower, jumper),
                FuncCommands.shootThreeRapid(follower, robot),
                new TurnCommand(follower, preLoad1Pose.getHeading(), true),
                new FollowPathCommand(follower, jumperToLoad1),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, load1),
                                new WaitCommand(400)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, load1ToJumper),
                FuncCommands.shootThreeRapid(follower, robot),
                new FollowPathCommand(follower, jumperToLoad2),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, load2),
                                new WaitCommand(400)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, load2ToJumper),
                FuncCommands.shootThreeRapid(follower, robot),
                new FollowPathCommand(follower, jumperToLoad3),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, load3),
                                new WaitCommand(400)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, load3ToJumper),
                FuncCommands.shootThreeRapid(follower, robot),
                new FollowPathCommand(follower, jumperToLoad2)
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
            schedule(autoSequence);
        }

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        MConstants.robotPos = follower.getPose();
        CommandScheduler.getInstance().run();

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("loop time", System.currentTimeMillis() - currTime);
        telemetry.update();
    }
}