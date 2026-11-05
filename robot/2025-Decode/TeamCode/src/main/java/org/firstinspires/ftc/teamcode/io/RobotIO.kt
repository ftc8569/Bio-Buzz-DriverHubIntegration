package org.firstinspires.ftc.teamcode.io

import com.qualcomm.hardware.limelightvision.LLResultTypes
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.utils.NormalizedRGBA

/***
 * This interface\ abstracts all the IO (to allow for optimization and simulation)
 */
interface RobotIO {
    // drive motor powers
    var frontRight: Double
    var frontLeft: Double
    var backRight: Double
    var backLeft: Double

    // drive encoder stuff
    fun initPinpoint()
    fun setPinpointPos(pose: Pose2D)
    fun pinpointGetPose(): Pose2D
    fun pinpointGetVel(): Pose2D
//    fun velocity(): Vector2d
    fun recalibratePinpoint()

    // intake
    var intake: Double
    fun intakeRPM(): Double

    // turntable
    var turntable: Double
    fun turntablePos(): Int

    // shooter
    var shooterMain: Double
    fun shooterMotorRPM(): Double

    // spice rack (continuous rotation)
    var spiceRack: Double
    fun spiceRackPos(): Int
    fun colorSensorRGBA(): NormalizedRGBA

    //Break
    var brakeFront: Double
    var brakeBack: Double

    // transfer angle
    var transfer: Double

    // hood servo
    var hood: Double

    // Limelight stuff
    fun limelightDetectedMotif(): Limelight.Motif?
    fun limelightLocalizationAprilTagCount(): Int
    fun limelightLocalization(): Pose2D?
    fun limelightLatencyMs(): Double
    fun yoinkCurrentLimelightTags(): MutableList<LLResultTypes.FiducialResult>?
    fun setLimelightYaw(yaw: Double)
    fun limelightGivenYaw(): Double

    // timing stuff
    fun currentTime(): Double
    fun resetTimer()
    fun timeStep(time: Double): Double

    fun getHubVoltage(): Double

    // TODO: figure out limelight abstraction
    // val limelight: Limelight3A = hardwareMap.get(Limelight3A::class.java, "limelight")

    fun startIO() {}
    fun stopIO() {}

    fun tick() {}
}