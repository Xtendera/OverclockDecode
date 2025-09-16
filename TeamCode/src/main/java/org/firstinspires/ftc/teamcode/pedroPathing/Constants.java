package org.firstinspires.ftc.teamcode.pedroPathing;

<<<<<<< HEAD
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import javax.annotation.processing.Filer;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(4.99f)
            .forwardZeroPowerAcceleration(-38.4f)
            .lateralZeroPowerAcceleration(-46.2f)
            .useSecondaryTranslationalPIDF(true)
            .useSecondaryDrivePIDF(false)
            .useSecondaryHeadingPIDF(false)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.08f, 0f, 0.02f, 0f))
            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0.0f, 0.0f, 0.02f, 0.0f))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.3, 0.0, 0.04, 0.0,0))
//            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.0, 0.0, 0.0, 0.0,0.0))
            .headingPIDFCoefficients(new PIDFCoefficients(0.05f, 0.0f, 0.04f, 0.5f));


//            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(0.02,0.01,0.02,0));


    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("frontRight")
            .rightRearMotorName("backRight")
            .leftRearMotorName("backLeft")
            .leftFrontMotorName("frontLeft")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(83.19f)
            .yVelocity(69f);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-2)
            .strafePodX(-6)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);
=======
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants();
>>>>>>> upstream

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
<<<<<<< HEAD
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
=======
>>>>>>> upstream
                .build();
    }
}
