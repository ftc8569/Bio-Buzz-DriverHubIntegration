package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.SubsystemBase
import com.bylazar.field.PanelsField
import com.pedropathing.geometry.Pose
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.utils.Kalman2DFusion
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import kotlin.math.PI
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.pow
import kotlin.math.sin

class Odometry(val robot: Robot, val isAuto: Boolean) : SubsystemBase() {

    private var hardware = robot.hardware
    private val kalman = Kalman2DFusion(0.05)

    // Robot pose (in meters)
    var x: Double = 0.0
    var y: Double = 0.0
    var heading: Double = 0.0 // radians

    var xSpeed: Double = 0.0
    var ySpeed: Double = 0.0
    var headingSpeed: Double = 0.0

    var lastX: Double = 0.0
    var lastY: Double = 0.0
    var lastHeading: Double = 0.0

    init {
        if (!isAuto) {
            if (Robot.isComingFromAuto) {
                // Pinpoint persists its pose from auto (in Pedro coords).
                // Convert to FTC coords and write back.
                val pose = robot.hardware.pinpointGetPose()
                val ftcPose = convertPedroCoordsToFTCCoords(
                    Pose(
                        pose.getX(DistanceUnit.INCH),
                        pose.getY(DistanceUnit.INCH),
                        pose.getHeading(AngleUnit.RADIANS),
                    )
                )
                robot.hardware.setPinpointPos(ftcPose)
            } else {
                robot.hardware.setPinpointPos(Pose2D(
                    DistanceUnit.METER, 0.0, 0.0,
                    AngleUnit.RADIANS, PI
                ))
            }

            val pose = robot.hardware.pinpointGetPose()
            x = pose.getX(DistanceUnit.METER)
            y = pose.getY(DistanceUnit.METER)
            heading = pose.getHeading(AngleUnit.RADIANS)
            lastX = x
            lastY = y
            lastHeading = heading
        }
    }

    var lastPodX: Double = 0.0
    var lastPodY: Double = 0.0

    var limelightMeasurement: Pair<Double, Double>? = null

    var lastTime = System.nanoTime()

    /**
     * Update function to update robot pose.
     */
    override fun periodic() {
        val newTime = System.nanoTime()
        val dt = (newTime-lastTime)/1.0e9
        lastTime = newTime

        if (!isAuto) {
            val pose = hardware.pinpointGetPose()

            val currentX = pose.getX(DistanceUnit.METER)
            val currentY = pose.getY(DistanceUnit.METER)

            val dx = currentX - lastPodX
            val dy = currentY - lastPodY

            lastPodX = currentX
            lastPodY = currentY

            val estimate = kalman.update(
                System.nanoTime()/(10.0.pow((9).toDouble())),
                dx,
                dy,
                currentX,
                currentY,
                limelightMeasurement,
                null
            )

            limelightMeasurement = null

            x = estimate.first
            y = estimate.second
            heading = pose.getHeading(AngleUnit.RADIANS)

            xSpeed = (x-lastX)/dt
            ySpeed = (y-lastY)/dt
            headingSpeed = (heading-lastHeading)/dt

            lastX = x
            lastY = y
            lastHeading = heading
        }

//        PanelsField.field.setOffsets(PanelsField.ps.DEFAULT_FTC)

        PanelsField.field.setStyle("blue", "red", 1.0)
        PanelsField.field.moveCursor(x*39.37, y*39.37)
        PanelsField.field.circle(10.0)
        PanelsField.field.line((x*39.37)+(20*cos(heading)), (y*39.37)+(20*sin(heading)))

        robot.telemetry.addData("Pos x", x, TelemetryGroups.ODOMETRY)
        robot.telemetry.addData("Pos y", y, TelemetryGroups.ODOMETRY)
        robot.telemetry.addData("Heading", Math.toDegrees(heading), TelemetryGroups.ODOMETRY)
        robot.telemetry.addData("Odometry Exec ms", (System.nanoTime() - newTime) / 1e6, TelemetryGroups.ODOMETRY)
    }

    fun resetPos() {
        hardware.setPinpointPos(Pose2D(
            DistanceUnit.METER,
            0.0,
            0.0,
            AngleUnit.RADIANS,
            0.0
        ))
    }

    // TODO: update this
    fun visionMeasurement(localization: Pose2D, posAlpha: Double, rotAlpha: Double) {
        // don't use vision measurement if robot or turntable is moving, or if shooter is running
        // (vibrations or rolling shutter reduce localization accuracy
        if (robot.turntable.speed.absoluteValue > 0.628 ||
            robot.odometry.xSpeed > 0.1 ||
            robot.odometry.ySpeed > 0.1 ||
            robot.odometry.headingSpeed > 0.1 ||
            (robot.shooter.isRunning && !robot.shooter.idleMode)) {
            return;
        }
//        hardware.setPinpointPos(localization)
//        x = (1 - posAlpha) * x + posAlpha * localization.getX(DistanceUnit.METER)
//        y = (1 - posAlpha) * y + posAlpha * localization.getY(DistanceUnit.METER)
//        headingOffsetFromLimelight = (1 - rotAlpha) * (headingOffsetFromLimelight) + rotAlpha * (headingRaw-localization.getHeading(AngleUnit.RADIANS))
        limelightMeasurement = Pair(localization.getX(DistanceUnit.METER), localization.getY(
            DistanceUnit.METER))
    }

    fun recalibratePinpoint() {
        hardware.recalibratePinpoint()
    }

    fun convertPedroCoordsToFTCCoords(pedro: Pose): Pose2D {
        return Pose2D(
            DistanceUnit.INCH,
            -(pedro.y-72),
            pedro.x-72,
            AngleUnit.RADIANS,
            normalizeAngle(pedro.heading + PI*0.5)
        )
    }

    fun updatePoseFromAutoPather(pose: Pose) {
        val ftcPose = convertPedroCoordsToFTCCoords(pose)
        x = ftcPose.getX(DistanceUnit.METER)
        y = ftcPose.getY(DistanceUnit.METER)
        heading = ftcPose.getHeading(AngleUnit.RADIANS)
    }

}