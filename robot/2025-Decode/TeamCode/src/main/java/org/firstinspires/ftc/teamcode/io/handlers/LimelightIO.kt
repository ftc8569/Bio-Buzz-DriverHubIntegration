package org.firstinspires.ftc.teamcode.io.handlers

import com.qualcomm.hardware.limelightvision.LLResultTypes
import com.qualcomm.hardware.limelightvision.Limelight3A
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference

class LimelightIO(limelight3A: Limelight3A) {

    private val limelight = limelight3A

    // Threading
    private var pollingThread: Thread? = null
    private val isRunning = AtomicBoolean(false)
    public val currentYaw = AtomicReference(0.0)

    // Thread-safe state variables
    private val _curMotif = AtomicReference<Limelight.Motif?>(null)
    var curMotif: Limelight.Motif?
        get() = _curMotif.get()
        private set(value) = _curMotif.set(value)

    private val _localizationTags = AtomicInteger(0)
    var localizationTags: Int
        get() = _localizationTags.get()
        set(value) = _localizationTags.set(value)

    private val _localization =
        AtomicReference<Pose2D?>(Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, 0.0))
    var localization: Pose2D?
        get() = _localization.get()
        private set(value) = _localization.set(value)

    private val _curTags = AtomicReference<MutableList<LLResultTypes.FiducialResult>?>(null)
    var curTags: MutableList<LLResultTypes.FiducialResult>?
        get() = _curTags.get()
        private set(value) = _curTags.set(value)

    // Latency tracking for compensation
    private val _totalLatencyMs = AtomicReference(0.0)
    var totalLatencyMs: Double
        get() = _totalLatencyMs.get()
        private set(value) = _totalLatencyMs.set(value)

    fun init() {
        limelight.pipelineSwitch(0)
        limelight.start()
    }

    fun startPolling() {
        if (isRunning.get()) return

        currentYaw.set(0.0)
        isRunning.set(true)
        pollingThread = Thread {
            while (isRunning.get() && !Thread.currentThread().isInterrupted) {
                pollLimelight()
                try {
                    Thread.sleep(10) // ~100Hz polling rate
                } catch (_: InterruptedException) {
                    break
                }
            }
        }.apply {
            name = "LimelightPolling"
            start()
        }
    }

    fun stopPolling() {
        isRunning.set(false)
        pollingThread?.let { thread ->
            thread.interrupt()
            try {
                thread.join(1000)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
        pollingThread = null
        limelight.stop()
    }

    fun updateYaw(yaw: Double) {
        currentYaw.set(yaw)
    }

    // looks through the AprilTags and updates the current motif if it detects the corresponding tag
    private fun updateMotif(fiducialResults: List<LLResultTypes.FiducialResult>) {
        for (result in fiducialResults) {
            if(arrayOf(21, 22, 23).contains(result.fiducialId)) {
                curMotif = when (result.fiducialId) {
                    21 -> Limelight.Motif.GPP
                    22 -> Limelight.Motif.PGP
                    else -> Limelight.Motif.PPG
                }
            }
        }
    }

    fun updateBotPosition(botpose: Pose3D) {
        val botY = botpose.position.y
        val botX = botpose.position.x
        val botRot = normalizeAngle((botpose.orientation.yaw * Math.PI) / 180.0)
        localization = Pose2D(DistanceUnit.METER, botX, botY, AngleUnit.RADIANS, botRot)
    }

    fun updateRotationsToGoals(tagResults: MutableList<LLResultTypes.FiducialResult>) {
//        for (tag in tagResults) {
//            if (tag.fiducialId == 20) {
//                blueTagX = tag.targetXDegrees
//            } else if (tag.fiducialId = 24) {
//                redTagX = tag.targetXDegrees
//            }
//        }
    }

    private fun pollLimelight() {
        val curYaw = currentYaw.get()

        limelight.updateRobotOrientation(curYaw)

        val result = limelight.latestResult
        if (result != null && result.isValid) {
            curTags = result.fiducialResults

            localizationTags = result.botposeTagCount

            // Track latency for debugging and potential compensation
            totalLatencyMs = result.captureLatency + result.targetingLatency

            if (result.botposeTagCount >= 1) {
                updateBotPosition(result.botpose_MT2)
                updateRotationsToGoals(result.fiducialResults)
            } else {
                localization = null
            }

            updateMotif(result.fiducialResults)
        } else {
            localization = null
            curTags = null
        }
    }

}