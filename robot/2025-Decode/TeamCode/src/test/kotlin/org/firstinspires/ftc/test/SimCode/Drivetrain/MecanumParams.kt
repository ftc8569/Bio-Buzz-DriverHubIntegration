package org.firstinspires.ftc.test.SimCode.Drivetrain

import com.arcrobotics.ftclib.geometry.Vector2d

data class MecanumParams(
    val mass: Double,
    val robotWidth: Double,
    val robotDepth: Double,
    val robotHeight: Double,
    val wheelRadius: Double,
    val wheelBase: Vector2d,
    val stallTorque: Double,
    val stallCurrent: Double,
    val freeSpeed: Double,
    val frictionCoeff: Double = 0.05
)