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

            .mass(8f)
            .forwardZeroPowerAcceleration(-29.76859d)
            .lateralZeroPowerAcceleration(-64.90133d)
            .useSecondaryHeadingPIDF(true)
            .useSecondaryDrivePIDF(false)
            .useSecondaryTranslationalPIDF(false)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.28f,0f,0.03f,0f))
//            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0f,0f,0.02f,0f))
            .headingPIDFCoefficients(new PIDFCoefficients(1.2f,0f,0f,0f))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(0.1f, 0f, 0f, 0f))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(1f,0,0,0.3f,0f))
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
            .xVelocity(75.22648d)
            .yVelocity(57.68244d)
//            .useBrakeModeInTeleOp(true)
            ;

    public static PinpointConstants localizerConstants = new PinpointConstants()

            .forwardPodY(6.5f) //13 3/4ths
            .strafePodX(0.472441f)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)

                .build();
    }
}