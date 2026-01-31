package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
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

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(15.19534d)
            .forwardZeroPowerAcceleration(-24.0532869d) // -26.062202620740116 -25.74176048236893 -26.171035686288253
            .lateralZeroPowerAcceleration(-59.373965d)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.15f, 0.0f, 0.02f, 0.02f))
            .headingPIDFCoefficients(new PIDFCoefficients(1.2f, 0f, 0.08f, 0.15f))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(0.7f,0f,0.08f,0.0005f))
            //            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(0.65f, 0.0f, 0.01f, 0.0005f))

            .useSecondaryHeadingPIDF(true)
            .useSecondaryDrivePIDF(true)
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.1f,0.0f,0.000008f,0.6f,0.0f))
            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.02f,0f,0.000007f,0.6f,0.01f))


            .centripetalScaling(0.0006f)


//            .translationalPIDFCoefficients(new PIDFCoefficients(0.13f, 0.0f, 0.015f, 0.02f))
//            .headingPIDFCoefficients(new PIDFCoefficients(0.9f, 0.0f, 0.03f, 0.015f))
//            .useSecondaryHeadingPIDF(true)
//            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.015f, 0.0f, 0.001f, 0.6f, 0.009f))
//            .useSecondaryDrivePIDF(false)
//            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.01f, 0.0f, 0.0f, 0.6f, 0.0f))
            .centripetalScaling(0.0006f)
            ;

//    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1.5f, 1.2f);

    public static PathConstraints pathConstraints = new PathConstraints(
            0.995,
            0.1,
            0.1,
            0.009,
            50,
            1,
            10,
            1.2
    );
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("frontRight")
            .rightRearMotorName("backRight")
            .leftRearMotorName("backLeft")
            .leftFrontMotorName("frontLeft")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(84.55169d) // 85.30513637272392 84.68011330431841 83.66982575664369
            .yVelocity(63.610491d); // 63.71409594918801 63.631969061423476  63.48540827233022

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(6.5f)
            .strafePodX(0.472441f)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
