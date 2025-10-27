package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.Mecanum;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;


import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static FollowerConstants followerConstants = new FollowerConstants()

            .mass(4.99f)
            .forwardZeroPowerAcceleration(-30.464054000599095f)
            .lateralZeroPowerAcceleration(-54.63170357625682f)
            .useSecondaryHeadingPIDF(false)
            .useSecondaryDrivePIDF(false)
            .useSecondaryTranslationalPIDF(false)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.15f,0f,0.02f,0f))
//            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0.05f,0f,0.01f,0f))
            .headingPIDFCoefficients(new PIDFCoefficients(0.8f,0f,0.05f,0f))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.6,0.08,0.06,0.3,0.01))
//            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.5,0.3,-0.005,0.3,0.5))

            // p = Proportional gain: speed or correcting strength
            // i = integral gain: eliminate steady-state bias
            // d = derivative gain: finds future error from derivative of the error
            // t = time interval "a larger T means more weight on past derivative values (more smoothing, slower response to change), whereas a smaller T means the derivative term is more "fresh"
            // f = feed forward or friction: "applies a minimum power output to the motors to compensate for the friction between the motors, wheels"
//            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.1,0,0.01,0.6,0.01))
            ;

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
            .xVelocity(83.7192853792446f)
            .yVelocity(69.11274346779652f)
            .useBrakeModeInTeleOp(true)
            ;

    public static PinpointConstants localizerConstants = new PinpointConstants()

            .forwardPodY(6.5f) //13 3/4ths
            .strafePodX(0.472441f)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 3.5, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)

                .build();
    }
}