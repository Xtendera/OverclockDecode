package org.firstinspires.ftc.teamcode.overclock.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous()
public class FarPushDunk3 extends OpMode {
    public boolean isInit = false;

    private boolean isThird = false;
    private boolean isSixth = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;

    private int pathState;

    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose strafePose = new Pose(95, 9, Math.toRadians(90));
    private final Pose dunkPose = new Pose(91, 109, Math.toRadians(34));
    private final Pose preLoadPose = new Pose(99, 83, Math.toRadians(0));
    private final Pose postLoadPose = new Pose(125, 83, Math.toRadians(0));

    private PathChain strafe, dunk, dunkToLoad, load;
    public void buildPaths() {
        strafe = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(strafePose)))
                .setConstantHeadingInterpolation(robot.fromRed(strafePose).getHeading())
                .build();
        dunk = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(strafePose), robot.fromRed(dunkPose)))
                .setLinearHeadingInterpolation(robot.fromRed(strafePose).getHeading(), robot.fromRed(dunkPose).getHeading())
                .build();
        dunkToLoad = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(dunkPose), robot.fromRed(preLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(dunkPose).getHeading(), robot.fromRed(preLoadPose).getHeading())
                .build();
        load = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(preLoadPose), robot.fromRed(postLoadPose)))
                .setLinearHeadingInterpolation(robot.fromRed(preLoadPose).getHeading(), robot.fromRed(postLoadPose).getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                robot.shooter.setShooterVel(MConstants.DUNK_SHOOTER_TPS);
                follower.followPath(strafe);
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    follower.followPath(dunk, true);
                    setPathState(2);
                }
                break;
            case 2:
                // This is "Shot 1" of a 3-shot batch
                if (!follower.isBusy() && robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                    robot.flipperServo.set(MConstants.FLIPPER_UP);
                    setPathState(3);
                }
                break;
            case 3:
                if (pathTimer.getElapsedTime() >= 500) {
                    robot.flipperServo.set(MConstants.FLIPPER_DOWN);
                    robot.intake.setIntakePower(MConstants.intakePower);
                    setPathState(4);
                }
                break;
            case 4:
                if (pathTimer.getElapsedTime() >= 2500 && !follower.isBusy()) {
                    robot.intake.setIntakePower(0.0d);
                    setPathState(5);
                }
                break;
            case 5:
                // This state handles "Shot 2" and "Shot 3"
                if (robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                    robot.flipperServo.set(MConstants.FLIPPER_UP); // This is a "shoot" command

                    if (!isSixth) {
                        // --- We are in BATCH 1 ---
                        if (!isThird) {
                            // This is Batch 1, Shot 2
                            // (Shot 1 was in state 2)
                            isThird = true;
                            setPathState(3); // Loop for next shot
                        } else {
                            // This is Batch 1, Shot 3
                            setPathState(6); // Go to pickup
                        }
                    } else {
                        // --- We are in BATCH 2 ---
                        // (isSixth is true)
                        // (isThird was reset to false in state 7)
                        if (!isThird) {
                            // This is Batch 2, Shot 2
                            // (Shot 1 was in state 2)
                            isThird = true;
                            setPathState(3); // Loop for next shot
                        } else {
                            // This is Batch 2, Shot 3
                            setPathState(-1); // All 6 shots done. Stop.
                        }
                    }
                    break;
                }
                break;
            case 6:
                if (pathTimer.getElapsedTime() > 700) {
                    follower.followPath(dunkToLoad);
                    setPathState(7);
                }
                break;
            case 7:
                if (!follower.isBusy()) {
                    robot.intake.setIntakePower(MConstants.intakePower);
                    follower.followPath(load, 0.5f, false);
                    setPathState(8);
                }
                break;
            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(dunk, true);
                    isThird = false; // Reset the "shot 2" counter
                    isSixth = true;  // Mark that we are in the second batch

                    // FIX 1: Jump to state 2 to start the 3-shot cycle correctly
                    setPathState(2);
                }
        }
    }

    @Override
    public void init() {

    }

    public void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();


        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(robot.fromRed(startPose));

        robot.hoodServo.set(MConstants.DUNK_HOOD);
    }

    @Override
    public void init_loop() {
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
    public void loop() {
        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        MConstants.robotPos = follower.getPose();
        robot.shooter.update(MConstants.robotPos);
        autonomousPathUpdate();

        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Target Shooter TPS", robot.shooter.getTargetVel());
//        telemetry.addData("")
        telemetry.update();
    }

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
}