package org.firstinspires.ftc.teamcode.utils

import kotlin.math.PI

/**
 * Normalizes an angle to the range [-π, π]
 *
 * @param angle Angle in radians
 */
fun normalizeAngle(angle: Double): Double {
    var a = angle
    while (a > PI) a -= 2 * PI
    while (a <= -PI) a += 2 * PI
    return a
}