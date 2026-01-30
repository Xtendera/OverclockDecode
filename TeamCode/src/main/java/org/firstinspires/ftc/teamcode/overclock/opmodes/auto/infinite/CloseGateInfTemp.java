package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.infinite;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.BezierPoint;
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
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.IntakeThreeCommand;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.ShootThreeCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class CloseGateInfTemp extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    private final Pose startPose = new Pose(126, 120, Math.toRadians(37));
    private final Pose shootPreloadPose = new Pose(100, 93, Math.toRadians(20));

    private final Pose loadMidControl1Pose = new Pose(80, 54);
    private final Pose loadMidPose = new Pose(129, 57, Math.toRadians(0));
    private final Pose shootMidControl1Pose = new Pose(92, 60);

    private final Pose shootPose = new Pose(92, 83, Math.toRadians(0));

    private final Pose gateControl1Pose = new Pose(104, 66);
    private final Pose gatePose = new Pose(132, 60f, Math.toRadians(37));

    private final Pose loadGoalPose = new Pose(122, 83, Math.toRadians(0));

    private final Pose loadParkPose = new Pose(99f, 37.5f, Math.toRadians(0));


    PathChain shootPreload, loadMid, shootMid, loadGate, shootGate, loadGoal, shootGoal, loadPark;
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
        loadGate = follower.pathBuilder()
                .addPath(new BezierCurve(shootPose, gateControl1Pose, gatePose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), gatePose.getHeading())
                .build();
        shootGate = follower.pathBuilder()
                .addPath(new BezierCurve(gatePose, gateControl1Pose, shootPose))
                .setLinearHeadingInterpolation(gatePose.getHeading(), shootPose.getHeading())
                .build();

        loadGoal = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, loadGoalPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), loadGoalPose.getHeading())
                .build();

        shootGoal = follower.pathBuilder()
                .addPath(new BezierLine(loadGoalPose, shootPose))
                .setLinearHeadingInterpolation(loadGoalPose.getHeading(), shootPose.getHeading())
                .build();

        loadPark = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, loadParkPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), loadParkPose.getHeading())
                .build();
    }

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    private SequentialCommandGroup intake() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> robot.intake.forceIntakePower(MConstants.intakePower)),
                new RunIntakeCommand(robot.intake, robot.shooter).withTimeout(1500),
//                new WaitCommand(1000),
                new InstantCommand(() -> robot.intake.stopIntake())
        );
    }

    private SequentialCommandGroup shoot() {
        return new SequentialCommandGroup(
//                new InstantCommand(() ->
//                        robot.shooter.setFlipper(MConstants.FLIPPER_UP)),
//                new WaitCommand(600),
//                new InstantCommand(() -> robot.shooter.setFlipper(MConstants.FLIPPER_DOWN))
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

//        robot.turretMotor.resetEncoder();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));
        MConstants.robotPos = robot.fromRed(startPose);

        // MAIN AUTO SEQUENCE!!!!!!!
        autoSequence = new SequentialCommandGroup(
                new FollowPathCommand(follower, shootPreload),
                shootThree(),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadMid),
                                new WaitCommand(400)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootMid),
                shootThree(),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadGate),
                                new WaitCommand(2500)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),

                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGate),
                shootThree(),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower)),
                new InstantCommand(() -> follower.setMaxPower(0.75f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadGoal),
                                new WaitCommand(400)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGoal),
                shootThree(),
                new FollowPathCommand(follower, loadPark)
                );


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
        telemetry.addData("Sensor Shooter", robot.intake.isSense3() || robot.shooter.isHolding);
        telemetry.addData("Sensor Mid", robot.intake.isSense2());
        telemetry.addData("Sensor Intake", robot.intake.isSense1());
        telemetry.update();
    }
}