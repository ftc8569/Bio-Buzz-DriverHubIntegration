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
import org.firstinspires.ftc.teamcode.common.Constants;

public class PedroConstants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(23)
            .forwardZeroPowerAcceleration(-30.9723)
            .lateralZeroPowerAcceleration(-66.1078) // actual is 12.1
            .translationalPIDFCoefficients(new PIDFCoefficients(0.19, 0.0, 0.023, 0.037))
            .headingPIDFCoefficients(new PIDFCoefficients(1.1, 0.0, 0.07, 0.022))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.009, 0.0, 0.0003, 0.6, 0.0))
            .centripetalScaling(0.001);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1.0);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("driveFrontRight")
            .rightRearMotorName("driveBackRight")
            .leftFrontMotorName("driveFrontLeft")
            .leftRearMotorName("driveBackLeft")
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(81.4192)
            .yVelocity(63.2477);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(Constants.xPodOffset/25.4)
            .strafePodX(Constants.yPodOffset/25.4)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);


    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }



}
