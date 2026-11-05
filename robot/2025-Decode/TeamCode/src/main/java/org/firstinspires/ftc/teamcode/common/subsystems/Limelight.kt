package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.SubsystemBase
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import kotlin.math.absoluteValue
import kotlin.math.sqrt

class Limelight(val robot: Robot): SubsystemBase() {
    private var hardware = robot.hardware
    private var telemetry = robot.telemetry

    // Tracking for jump detection
    private var lastValidX: Double? = null
    private var lastValidY: Double? = null
    private var lastMeasurementTime: Long = 0

    // Statistics for debugging
    private var totalMeasurements = 0
    private var acceptedMeasurements = 0
    private var rejectedForTagCount = 0
    private var rejectedForBounds = 0
    private var rejectedForJump = 0

    @Configurable
    object LimelightConstants {
        // Minimum tags required for localization
        var MIN_TAGS_FOR_LOCALIZATION = 1

        // Maximum allowed jump from last valid position (meters)
        var MAX_POSITION_JUMP = 0.5

        // Time threshold to reset jump detection (ms) - if no valid reading for this long, accept any reading
        var JUMP_RESET_TIME_MS = 1000L

        // Field bounds (meters from center)
        var FIELD_BOUND = 1.83

        // Base alpha values (will be adjusted by quality)
        var posAlpha = 0.15
        var rotAlpha = 0.1

        // Quality scaling - more tags = higher alpha (more trust)
        var ALPHA_PER_EXTRA_TAG = 0.1  // Add this much alpha per tag above minimum
        var MAX_ALPHA = 0.4  // Cap the alpha at this value
    }

    enum class Team {
        BLUE,
        RED
    }

    enum class Motif {
        GPP,
        PGP,
        PPG
    }

    /***
     * Calculates the position of the target relative to the robot.
     * @return An array of doubles representing the position of the target in the form [x, y, z].
     */
    override fun periodic() {
        telemetry.addData("Motif", hardware.limelightDetectedMotif(), TelemetryGroups.LIMELIGHT)

        val tagCount = hardware.limelightLocalizationAprilTagCount()
        totalMeasurements++

        // Require minimum number of tags for reliable localization
        if (tagCount < LimelightConstants.MIN_TAGS_FOR_LOCALIZATION) {
            telemetry.addData("LL Reject", "Tags: $tagCount < ${LimelightConstants.MIN_TAGS_FOR_LOCALIZATION}", TelemetryGroups.LIMELIGHT)
            rejectedForTagCount++
            addDebugTelemetry(tagCount, null, null, "LOW_TAGS")
            return
        }

        val localization = hardware.limelightLocalization() ?: return

        val x = localization.getX(DistanceUnit.METER)
        val y = localization.getY(DistanceUnit.METER)
        telemetry.addData("BotPose X", x, TelemetryGroups.LIMELIGHT)
        telemetry.addData("BotPose Y", y, TelemetryGroups.LIMELIGHT)
        telemetry.addData("BotPose Rot", localization.getHeading(AngleUnit.RADIANS), TelemetryGroups.LIMELIGHT)

        // Field bounds check
        if (x.absoluteValue > LimelightConstants.FIELD_BOUND || y.absoluteValue > LimelightConstants.FIELD_BOUND) {
            rejectedForBounds++
            addDebugTelemetry(tagCount, x, y, "OUT_OF_BOUNDS")
            return
        }

        // Jump detection - reject measurements that jump too far from last valid position
        val currentTime = System.currentTimeMillis()
        val timeSinceLastValid = currentTime - lastMeasurementTime

        if (lastValidX != null && lastValidY != null && timeSinceLastValid < LimelightConstants.JUMP_RESET_TIME_MS) {
            val jump = sqrt((x - lastValidX!!).let { it * it } + (y - lastValidY!!).let { it * it })

            if (jump > LimelightConstants.MAX_POSITION_JUMP) {
                rejectedForJump++
                addDebugTelemetry(tagCount, x, y, "JUMP: ${String.format("%.2f", jump)}m")
                return
            }
        }

        // Calculate quality-adjusted alpha based on tag count
        val extraTags = tagCount - LimelightConstants.MIN_TAGS_FOR_LOCALIZATION
        val qualityBonus = extraTags * LimelightConstants.ALPHA_PER_EXTRA_TAG
        val adjustedPosAlpha = (LimelightConstants.posAlpha + qualityBonus).coerceAtMost(LimelightConstants.MAX_ALPHA)
        val adjustedRotAlpha = (LimelightConstants.rotAlpha + qualityBonus).coerceAtMost(LimelightConstants.MAX_ALPHA)

        // Update tracking for jump detection
        lastValidX = x
        lastValidY = y
        lastMeasurementTime = currentTime
        acceptedMeasurements++

        addDebugTelemetry(tagCount, x, y, "OK (α=${String.format("%.2f", adjustedPosAlpha)})")

        robot.odometry.visionMeasurement(
            localization,
            adjustedPosAlpha,
            adjustedRotAlpha
        )
    }

    private fun addDebugTelemetry(tagCount: Int, x: Double?, y: Double?, status: String) {
        telemetry.addData("LL Tags", tagCount, TelemetryGroups.LIMELIGHT)
        telemetry.addData("LL Status", status, TelemetryGroups.LIMELIGHT)
        if (x != null && y != null) {
            telemetry.addData("LL Raw Pos", "(${String.format("%.2f", x*39.37)}in, ${String.format("%.2f", y*39.37)}in)", TelemetryGroups.LIMELIGHT)
        }
        telemetry.addData("LL Given Angle", hardware.limelightGivenYaw(), TelemetryGroups.LIMELIGHT)
        telemetry.addData("LL Latency", "${String.format("%.1f", hardware.limelightLatencyMs())}ms", TelemetryGroups.LIMELIGHT)
        val acceptRate = if (totalMeasurements > 0) (acceptedMeasurements * 100 / totalMeasurements) else 0
        telemetry.addData("LL Accept Rate", "$acceptRate% ($acceptedMeasurements/$totalMeasurements)", TelemetryGroups.LIMELIGHT)
        telemetry.addData("LL Rejects", "Tags:$rejectedForTagCount Bounds:$rejectedForBounds Jump:$rejectedForJump", TelemetryGroups.LIMELIGHT)
    }

    // Reset statistics (can be called between matches for fresh data)
    fun resetStatistics() {
        totalMeasurements = 0
        acceptedMeasurements = 0
        rejectedForTagCount = 0
        rejectedForBounds = 0
        rejectedForJump = 0
        lastValidX = null
        lastValidY = null
    }

}