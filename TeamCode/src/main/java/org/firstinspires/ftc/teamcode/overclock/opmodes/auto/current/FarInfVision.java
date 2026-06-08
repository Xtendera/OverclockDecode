package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.current;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.BezierPoint;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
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
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.BoundedList;
import org.firstinspires.ftc.teamcode.overclock.globals.Drawing;
import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.SolverCommands;
import org.firstinspires.ftc.teamcode.overclock.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(group = "AAA")
public class FarInfVision extends CommandOpMode {

    double DYNAMIC_SHOOT_HEADING = 6;

    private final Robot robot = Robot.getInstance();
    private final Pose start = new Pose(103.5, 8, Math.toRadians(0));
    private final Pose loadParkPose = new Pose(129, 35, Math.toRadians(0));
    private final Pose loadParkControlPoint1Pose = new Pose(90.9d, 37.6d);
    private final Pose loadHumanPose = new Pose(132, 8, Math.toRadians(0));
    private final Pose loadHumanBackPose = new Pose(132, 11, Math.toRadians(0));
    private final Pose loadHumanInfPose = new Pose(132, 36, Math.toRadians(0));
    private final Pose shootPose = new Pose(100, 8, Math.toRadians(0));
    private final Pose shoot2Pose = new Pose(85, 22.5, Math.toRadians(DYNAMIC_SHOOT_HEADING));
    private final Pose endPose = new Pose(132, 12, Math.toRadians(90));
    public boolean isInit = false;
    SequentialCommandGroup autoSequence;
    //    int infState = 0;
    boolean infState = true;
    private Follower follower;
    private Timer opmodeTimer;
    private PathChain loadPark, loadHuman;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    public void buildPaths() {
        loadHuman = follower.pathBuilder()
                // FORWARD
                .addPath(new BezierLine(robot.fromRed(start), robot.fromRed(loadHumanPose)))
                .setLinearHeadingInterpolation(robot.fromRed(start).getHeading(), robot.fromRed(loadHumanPose).getHeading())
                // BACKWARD
                .addPath(new BezierLine(robot.fromRed(loadHumanPose), robot.fromRed(loadHumanBackPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanPose).getHeading(), robot.fromRed(loadHumanBackPose).getHeading())
                // FORWARD
                .addPath(new BezierLine(robot.fromRed(loadHumanBackPose), robot.fromRed(loadHumanPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanBackPose).getHeading(), robot.fromRed(loadHumanPose).getHeading())
                // SHOOT
                .addPath(new BezierLine(robot.fromRed(loadHumanPose), robot.fromRed(shootPose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadHumanPose).getHeading(), robot.fromRed(shootPose).getHeading())
                .build();

        loadPark = follower.pathBuilder()
                .addPath(new BezierCurve(robot.fromRed(shootPose), robot.fromRed(loadParkControlPoint1Pose), robot.fromRed(loadParkPose)))
                .setLinearHeadingInterpolation(robot.fromRed(shootPose).getHeading(), robot.fromRed(loadParkPose).getHeading())
                .addPath(new BezierLine(robot.fromRed(loadParkPose), robot.fromRed(shoot2Pose)))
                .setLinearHeadingInterpolation(robot.fromRed(loadParkPose).getHeading(), robot.fromRed(shoot2Pose).getHeading())
                .build();
    }

//    double biggestBlobSize = 0.0d;
//    double biggestBlobX = 0.0d;

    public static class Detection {
        double blobSize, blobX;
    }

    BoundedList<Detection> blobs = new BoundedList<>(9);

    public double getVisionY(double blobX) {
        double viewWidth = 640;
        double viewWidthIn = 48.0d;

        // Interpolate pixel -> inch
        double interp = blobX / viewWidth;

        if (MConstants.ALLIANCE_COLOR == MConstants.AllianceColor.RED) {
            interp = 1.0 - interp;
        }

        return (interp * viewWidthIn) + 3.0d;
    }

    public void resetVisionBlob() {
        blobs = new BoundedList<>(9);
    }

    public void updateVisionBlob() {
        LLResult result = robot.ll.getLatestResult();

        double[] pyResult = result.getPythonOutput();

        if (pyResult[0] > 0) { // If there is a detected/valid blob
            Detection det = new Detection();
            det.blobSize = pyResult[3];
            det.blobX = pyResult[1];
            blobs.push(det);
        }
    }

    public PathChain getVisionPathChain() {
        double visionY = 8.0d;

        double biggestBlobSize = 0.0d, biggestBlobX = 0.0d;

        for (Detection blob:
                blobs.getList()) {
            if (blob.blobSize >= biggestBlobSize) {
                biggestBlobSize = blob.blobSize;
                biggestBlobX = blob.blobX;
            }
        }

        if (biggestBlobSize != 0.0d) {
            visionY = Math.max(getVisionY(biggestBlobX), 8.0d);
        }

        Pose visionPose = robot.fromRed(new Pose(132, visionY, Math.toRadians(0)));

        if (visionY - 8.0d <= 4.0d) {
            visionPose = robot.fromRed(new Pose(132, 8, Math.toRadians(0)));
            return follower.pathBuilder()
                    .addPath(new BezierCurve(robot.fromRed(shoot2Pose), robot.fromRed(new Pose(100.9, 8.1)), visionPose))
                    .setTangentHeadingInterpolation()
                    .addPath(new BezierLine(visionPose, robot.fromRed(shoot2Pose)))
                    .setLinearHeadingInterpolation(visionPose.getHeading(), robot.fromRed(shoot2Pose).getHeading())
                    .build();
        }

        return follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(shoot2Pose), visionPose))
                .setLinearHeadingInterpolation(robot.fromRed(shoot2Pose).getHeading(), visionPose.getHeading())
                .addPath(new BezierLine(visionPose, robot.fromRed(shoot2Pose)))
                .setLinearHeadingInterpolation(visionPose.getHeading(), robot.fromRed(shoot2Pose).getHeading())
                .build();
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

        robot.swivel.set(MConstants.SWIVEL_FIELD);
        robot.ll.pipelineSwitch(2);

        robot.intake.stopIntake();

//        robot.tipperServo.set(MConstants.TIPPER_CLOSED);

        opmodeTimer = new Timer();

        autoSequence = new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.shooter.setGate(MConstants.GATE_CLOSE);
                    robot.shooter.setKicker(0.0d);
                    robot.intake.stopIntake();

                    robot.shooter.setSetPose(robot.fromRed(start));
                }),
                new ParallelCommandGroup(
                        SolverCommands.shootThreeRapidStart(follower, robot),
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.forceIntakePower(1.0d)),
                                new WaitCommand(600),
                                new InstantCommand(() -> robot.intake.stopIntake())
                        )
                ),
                // COLLECTING HP ROW
                new InstantCommand(() -> robot.shooter.setSetChain(loadHuman)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, loadHuman).withTimeout(4000),
                new InstantCommand(() -> robot.intake.stopIntake()),
                SolverCommands.shootThreeRapidU(follower, robot),
                // COLLECTING PARK ROW
                new InstantCommand(() -> robot.shooter.setSetChain(loadPark)),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                new FollowPathCommand(follower, loadPark),
                new InstantCommand(() -> robot.intake.stopIntake()),
                new InstantCommand(this::resetVisionBlob),
                new InstantCommand(() -> robot.ll.captureSnapshot("farInfVisionBall")),
                new ParallelRaceGroup(
                        SolverCommands.shootThreeRapidU(follower, robot),
                        new RepeatCommand(
                                new InstantCommand(this::updateVisionBlob)
                        )
                ),
                new InstantCommand(() -> robot.shooter.setSetPose(shoot2Pose)),
                new RepeatCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.INTAKE_POWER)),
                                new InstantCommand(() -> follower.followPath(getVisionPathChain())),
                                new WaitUntilCommand(() -> !follower.isBusy()),
                                new InstantCommand(this::resetVisionBlob),
                                new InstantCommand(() -> robot.ll.captureSnapshot("farInfVisionBall")),
                                new ParallelRaceGroup(
                                        SolverCommands.shootThreeRapidU(follower, robot),
                                        new RepeatCommand(
                                                new InstantCommand(this::updateVisionBlob)
                                        )
                                )
                        ),
                        () -> opmodeTimer.getElapsedTimeSeconds() >= 29.0d
                ),
                SolverCommands.closeGate(robot),
                new InstantCommand(() -> follower.breakFollowing()),
                new InstantCommand(() -> follower.followPath(follower.pathBuilder()
                        .addPath(new BezierLine(follower.getPose(), robot.fromRed(endPose)))
                        .setLinearHeadingInterpolation(follower.getHeading(), robot.fromRed(endPose).getHeading())
                        .build()))
        );
    }

    double lastLL = 0.0f;

    @Override
    public void initialize_loop() {
        Drawing.init();
        if (isInit) {
            telemetry.addData("Turret Position", robot.turretMotor.getCurrentPosition());
            telemetry.addData("Constants Pos", MConstants.robotPos);

            LLResult result = robot.ll.getLatestResult();

            double[] pyResult = result.getPythonOutput();
            if (pyResult[0] > 0) {
                lastLL = getVisionY(pyResult[1]);
            }

            telemetry.addData("LimeLight Y", lastLL);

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

        robot.shooter.update(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        // Feedback to Driver Hub for debugging
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }
}
