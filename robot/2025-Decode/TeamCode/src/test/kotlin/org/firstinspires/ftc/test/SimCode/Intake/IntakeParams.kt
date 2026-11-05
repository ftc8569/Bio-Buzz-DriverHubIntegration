package org.firstinspires.ftc.test.SimCode.Intake

import com.arcrobotics.ftclib.geometry.Vector2d

data class IntakeParams(
    val stallTorque: Double,
    val stallCurrent: Double,
    val freeSpeed: Double,
    val inertia: Double,
    val frictionCoeff: Double = 0.6
)