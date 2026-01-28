package org.firstinspires.ftc.teamcode.overclock.opmodes.auto.infinite;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.overclock.globals.MConstants;
import org.firstinspires.ftc.teamcode.overclock.globals.Robot;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.IntakeThreeCommand;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.ShootThreeCommand;
import org.firstinspires.ftc.teamcode.overclock.opmodes.auto.common.TeamSelection;
import org.firstinspires.ftc.teamcode.overclock.subsystems.Drive;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Autonomous()
public class CloseGateInf extends CommandOpMode {
    public boolean isInit = false;
    private final Robot robot = Robot.getInstance();
    private Follower follower;

    SequentialCommandGroup autoSequence;

    // VERY IMPORTANT: If this is not set, bad things will happen
    @Override
    public void initialize() {
        disable();
    }

    PathChain shootPreload, loadMid, shootMid, loadGate, shootGate;
    public void buildPaths() {
        Drive.CloseGateInf closeGateInf = robot.drive.closeGateInf;

        shootPreload = follower.pathBuilder()
                .addPath(new BezierLine(closeGateInf.start, closeGateInf.shootPreload))
                .setLinearHeadingInterpolation(closeGateInf.start.getHeading(), closeGateInf.shootPreload.getHeading())
                .build();

        loadMid = follower.pathBuilder()
                .addPath(new BezierCurve(closeGateInf.shootPreload, closeGateInf.loadMidControl1, closeGateInf.loadMid))
                .setLinearHeadingInterpolation(closeGateInf.shootPreload.getHeading(), closeGateInf.loadMid.getHeading())
                .build();
        shootMid = follower.pathBuilder()
                .addPath(new BezierCurve(closeGateInf.loadMid, closeGateInf.shootMidControl1, closeGateInf.shoot))
                .setLinearHeadingInterpolation(closeGateInf.loadMid.getHeading(), closeGateInf.shoot.getHeading())
                .build();
        loadGate = follower.pathBuilder()
                .addPath(new BezierCurve(closeGateInf.shoot, closeGateInf.gateControl1, closeGateInf.gate))
                .setLinearHeadingInterpolation(closeGateInf.shoot.getHeading(), closeGateInf.gate.getHeading())
                .build();
        shootGate = follower.pathBuilder()
                .addPath(new BezierCurve(closeGateInf.gate, closeGateInf.gateControl1, closeGateInf.shoot))
                .setLinearHeadingInterpolation(closeGateInf.gate.getHeading(), closeGateInf.shoot.getHeading())
                .build();
    }

    public void initialize_selected() {
        robot.init(hardwareMap);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.turretMotor.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.turretMotor.setRunMode(Motor.RunMode.RawPower);
        robot.turretMotor.resetEncoder();

        follower = Constants.createFollower(hardwareMap);

        buildPaths();

        follower.setStartingPose(robot.drive.closeGateInf.start);

        MConstants.robotPos = robot.drive.closeGateInf.start;

        autoSequence = new SequentialCommandGroup(
                new FollowPathCommand(follower, shootPreload),
                new ShootThreeCommand(follower, robot.shooter, robot.intake),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower)),
                new InstantCommand(() -> follower.setMaxPower(0.65f)),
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
                new ShootThreeCommand(follower, robot.shooter, robot.intake),
                new InstantCommand(() -> robot.intake.setIntakePower(MConstants.intakePower)),
                new InstantCommand(() -> follower.setMaxPower(0.65f)),
                new ParallelRaceGroup(
                        new SequentialCommandGroup(
                                new FollowPathCommand(follower, loadGate),
                                new WaitCommand(4000)
                        ),
                        new IntakeThreeCommand(robot.intake, robot.shooter)
                ),
                new InstantCommand(() -> follower.setMaxPower(1.0f)),

                new InstantCommand(() -> robot.intake.stopIntake()),
                new FollowPathCommand(follower, shootGate),
                new ShootThreeCommand(follower, robot.shooter, robot.intake)
        );
    }

    @Override
    public void initialize_loop() {
        if (TeamSelection.showTeamSelection(gamepad1, telemetry, isInit)) {
            isInit = true;
            initialize_selected();
        }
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
        telemetry.update();
    }
}
