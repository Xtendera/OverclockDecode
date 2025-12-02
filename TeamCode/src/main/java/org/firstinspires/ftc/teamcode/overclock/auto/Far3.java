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
public class Far3 extends OpMode {
    public boolean isInit = false;

    private boolean isThird = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;

    private int pathState;

    private final Pose startPose = new Pose(80, 9, Math.toRadians(90));
    private final Pose s3Pose = new Pose(85, 17, Math.toRadians(59));

    private final Pose leavePose = new Pose(98, 35, Math.toRadians(0));

    private PathChain s3, leave;
    public void buildPaths() {
        s3 = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(startPose), robot.fromRed(s3Pose)))
                .setLinearHeadingInterpolation(robot.fromRed(startPose).getHeading(), robot.fromRed(s3Pose).getHeading())
                .build();
        leave = follower.pathBuilder()
                .addPath(new BezierLine(robot.fromRed(s3Pose), robot.fromRed(leavePose)))
                .setLinearHeadingInterpolation(robot.fromRed(s3Pose).getHeading(), robot.fromRed(leavePose).getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                robot.shooter.setShooterVel(MConstants.S3_SHOOTER_TPS);
                follower.followPath(s3, true);
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy() && robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                    robot.flipperServo.set(MConstants.FLIPPER_UP);
                    setPathState(2);
                }
                break;
            case 2:
                if (pathTimer.getElapsedTime() >= 500) {
                    robot.flipperServo.set(MConstants.FLIPPER_DOWN);
                    robot.intake.setIntakePower(MConstants.intakePower);
                    setPathState(3);
                }
                break;
            case 3:
                if (pathTimer.getElapsedTime() >= 3500) {
                    robot.intake.setIntakePower(0.0d);
                    setPathState(4);
                }
                break;
            case 4:
                if (robot.thres(robot.shooterMotor.getCorrectedVelocity(), robot.shooter.getTargetVel(), MConstants.SHOOTER_TPS_THRESHOLD)) {
                    robot.flipperServo.set(MConstants.FLIPPER_UP);
                    if (isThird) {
                        setPathState(5);
                        break;
                    } else {
                        isThird = true;
                        setPathState(2);
                    }
                }
                break;
            case 5:
                if (pathTimer.getElapsedTime() >= 500) {
                    follower.followPath(leave);
                    setPathState(6);
                }
                break;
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

        robot.hoodServo.set(MConstants.S3_HOOD);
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
        autonomousPathUpdate();

        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Target Velocity", robot.shooter.getTargetVel());
        telemetry.addData("Shooter Velocity", robot.shooterMotor.getCorrectedVelocity());
        telemetry.addData("Pose", robot.fromRed(startPose));
        telemetry.addData("Pose", startPose);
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
