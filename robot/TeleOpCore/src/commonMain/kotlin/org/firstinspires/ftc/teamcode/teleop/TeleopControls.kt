package org.firstinspires.ftc.teamcode.teleop

import kotlin.math.abs
import kotlin.math.roundToInt

enum class TeleopControlMode {
    MANUAL_POWER,
    VELOCITY_LQR,
    @Deprecated("Use VELOCITY_LQR")
    VELOCITY_PID
}

const val TELEOP_DEFAULT_SHOOTER_PRESET = 0.72
const val TELEOP_MAX_MOTOR_RPM = 4500.0

/** Default-on collection assist, toggled once per left-stick button press. */
class DriveIntakeControls {
    var enabled = true
        private set
    private var previousButton = false

    fun update(button: Boolean) {
        if (button && !previousButton) enabled = !enabled
        previousButton = button
    }

    fun minimumPower(drivePower: Double): Double =
        if (enabled && abs(drivePower) > 0.5) 0.45 else 0.0
}

/** Hold Y for manual shooting; preset adjustments happen once per D-pad press. */
class ShooterControls {
    private var presetSteps = (TELEOP_DEFAULT_SHOOTER_PRESET / 0.005).roundToInt()
    val preset: Double get() = presetSteps * 0.005
    var mode = TeleopControlMode.VELOCITY_LQR
        private set
    val velocityTargetRpm: Double?
        get() = if (mode == TeleopControlMode.VELOCITY_LQR)
            preset * TELEOP_MAX_MOTOR_RPM else null
    private var previousUp = false
    private var previousDown = false

    fun update(y: Boolean, up: Boolean, down: Boolean) {
        mode = if (y) TeleopControlMode.MANUAL_POWER else TeleopControlMode.VELOCITY_LQR
        if (up && !previousUp && !down) presetSteps = (presetSteps + 1).coerceAtMost(200)
        if (down && !previousDown && !up) presetSteps = (presetSteps - 1).coerceAtLeast(0)
        previousUp = up
        previousDown = down
    }

    fun requestedPower(reverse: Boolean, velocityShoot: Boolean): Double = when {
        reverse -> -0.8
        mode == TeleopControlMode.MANUAL_POWER || velocityShoot -> preset
        else -> 0.0
    }
}

/** Resolve feeding every loop; a trigger cannot bypass RPM readiness in LQR shooting. */
object FeedControls {
    fun intakePower(
        stop: Boolean,
        manualPower: Double,
        shooterPower: Double,
        preset: Double,
        mode: TeleopControlMode,
        feedReady: Boolean,
        manualBlockerOpen: Boolean,
        minimumPower: Double = 0.0
    ): Double {
        if (stop) return 0.0
        val manual = if (manualPower.isFinite()) manualPower.coerceIn(-1.0, 1.0) else 0.0
        if (manual < 0.0) return manual
        val minimum = if (minimumPower.isFinite()) minimumPower.coerceIn(0.0, 1.0) else 0.0
        if (shooterPower > 0.0) {
            val canFeed = feedReady ||
                (mode == TeleopControlMode.MANUAL_POWER && manualBlockerOpen)
            if (!canFeed) return 0.0
            return maxOf(minimum, if (manual > 0.0) manual else preset.coerceIn(0.0, 1.0))
        }
        return maxOf(manual, minimum)
    }
}
