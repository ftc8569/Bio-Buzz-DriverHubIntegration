package org.firstinspires.ftc.test.SimCode

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import kotlin.math.PI
import kotlin.random.Random

class IMU {

    private var imuAngles = YawPitchRollAngles(AngleUnit.RADIANS, 0.0, 0.0, 0.0, (1.0e9/Constants.targetUpdateFrequency).toLong())

    fun getAngles(): YawPitchRollAngles {
        return imuAngles;
    }

    fun resetYaw() {
        imuAngles = YawPitchRollAngles(
            AngleUnit.RADIANS,
            0.0,
            imuAngles.pitch,
            imuAngles.roll,
            imuAngles.acquisitionTime
        )
    }

    private fun calculateNewAngle(angle: Double, angleOffset: Double, dt: Double): Double {
        val newAngle = angle +
                Random.nextDouble(-SimParameters.IMUParams.gyroAngularWhiteNoise, SimParameters.IMUParams.gyroAngularWhiteNoise)*dt +
                SimParameters.IMUParams.gyroAngularDrift*dt +
                angleOffset
        return normalizeAngle(newAngle)
    }

    fun tick(dt: Double, angleOffset: Double) {
        // simulate noise in IMU
        val newYaw = calculateNewAngle(imuAngles.yaw, angleOffset, dt);
        val newPitch = calculateNewAngle(imuAngles.pitch, 0.0, dt);
        val newRoll = calculateNewAngle(imuAngles.roll, 0.0, dt);

        imuAngles = YawPitchRollAngles(AngleUnit.RADIANS, newYaw, newPitch, newRoll, (dt*1.0e9).toLong())
    }

}