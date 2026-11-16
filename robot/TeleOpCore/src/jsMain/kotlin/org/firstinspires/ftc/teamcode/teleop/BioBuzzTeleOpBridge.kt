@file:OptIn(ExperimentalJsExport::class)

package org.firstinspires.ftc.teamcode.teleop

import kotlin.js.ExperimentalJsExport
import kotlin.js.JsExport

/** JavaScript facade over the same stateful control helpers used by the FTC OpMode. */
@JsExport
class BioBuzzTeleOpBridge {
    private val driveIntake = DriveIntakeControls()
    private val shooter = ShooterControls()

    fun updateShooter(y: Boolean, up: Boolean, down: Boolean): String {
        shooter.update(y, up, down)
        return shooter.mode.name
    }

    fun requestedShooterPower(reverse: Boolean, velocityShoot: Boolean): Double =
        shooter.requestedPower(reverse, velocityShoot)

    fun shooterPreset(): Double = shooter.preset

    fun minimumIntakePower(button: Boolean, drivePower: Double): Double {
        driveIntake.update(button)
        return driveIntake.minimumPower(drivePower)
    }

    fun intakePower(
        stop: Boolean,
        manualPower: Double,
        shooterPower: Double,
        feedReady: Boolean,
        manualBlockerOpen: Boolean,
        manualMode: Boolean,
        minimumPower: Double
    ): Double = FeedControls.intakePower(
        stop,
        manualPower,
        shooterPower,
        0.6,
        if (manualMode) TeleopControlMode.MANUAL_POWER else TeleopControlMode.VELOCITY_LQR,
        feedReady,
        manualBlockerOpen,
        minimumPower
    )
}
