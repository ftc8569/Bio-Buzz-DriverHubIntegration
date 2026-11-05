package org.firstinspires.ftc.test.SimCode.Drivetrain

import org.firstinspires.ftc.teamcode.common.subsystems.Drivetrain
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import org.firstinspires.ftc.test.SimCode.SimIO
import org.joml.Vector2d
import org.ode4j.ode.DWorld
import org.ode4j.ode.OdeHelper
import org.opencv.core.Mat
import kotlin.math.PI
import kotlin.math.absoluteValue
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class Mecanum(val simIO: SimIO, val mecanumParams: MecanumParams) {

    val body = OdeHelper.createBody(simIO.physicsSim.world)
    val bodyGeom = OdeHelper.createBox(simIO.physicsSim.space,
        mecanumParams.robotWidth,
        mecanumParams.robotDepth,
        mecanumParams.robotHeight
    )

    init {
        val bodyMass = OdeHelper.createMass()
        bodyMass.setBoxTotal(
            mecanumParams.mass,
            mecanumParams.robotWidth,
            mecanumParams.robotDepth,
            mecanumParams.robotHeight
        )
        body.mass = bodyMass
        body.setPosition(0.0, 0.0, mecanumParams.robotHeight / 2.0)
        body.gravityMode = false
        body.linearDamping = 0.035
        bodyGeom.body = body
        bodyGeom.setPosition(body.position)
    }

    val params = mecanumParams

    var pos: Vector2d = Vector2d(0.0, 0.0)
    var heading = 0.0;

    fun physicsTick(frontRight: Double, frontLeft: Double, backRight: Double, backLeft: Double) {
        val frontRightForce = calcMotorForce(frontRight)
        val frontLeftForce = calcMotorForce(frontLeft)
        val backRightForce = calcMotorForce(backRight)
        val backLeftForce = calcMotorForce(backLeft)

        var x_force = (frontLeftForce - frontRightForce - backLeftForce + backRightForce) * (sqrt(2.0) /2.0)
        var y_force = (frontLeftForce + frontRightForce + backLeftForce + backRightForce) * (sqrt(2.0) /2.0)

        // todo use forces for rotation
        val rotation_power = -frontLeftForce + frontRightForce - backLeftForce + backRightForce


        // todo actually calculate friction
//        val frictionForce = params.mass * 9.81 * params.frictionCoeff
//        if (posVel.x != 0.0) {
//            x_force += (if (posVel.x > 0) { -frictionForce } else { frictionForce })
//            if (posVel.x.absoluteValue < 1e-2) {
//                x_force = 0.0
//                posVel.x = 0.0
//            }
//        }
//        if (posVel.y != 0.0) {
//            y_force += (if (posVel.y > 0) { -frictionForce } else { frictionForce })
//            if (posVel.y.absoluteValue < 1e-2) {
//                y_force = 0.0
//                posVel.y = 0.0
//            }
//        }


        body.addForce(
            x_force * cos(heading) - y_force * sin(heading),
            x_force * sin(heading) + y_force * cos(heading),
            0.0
        );
        body.setAngularVel(0.0, 0.0, rotation_power * params.frictionCoeff)
        body.setPosition(body.position.get0(), body.position.get1(), mecanumParams.robotHeight / 2.0)
    }

    fun calcMotorForce(power: Double): Double {
        val torquePerAmp = params.stallTorque / params.stallCurrent
        // back-emf (V per rad/s)
        val backEmf = 12.0 / params.freeSpeed
        val windingResistance = 12.0 / params.stallCurrent

        // TODO: properly simulate back EMF
//        val amps = (power*12.0 - backEmf * params.freeSpeed) / windingResistance
        val amps = (power*12.0) / windingResistance
        val torque = torquePerAmp * amps

        val motorForce = torque / params.wheelRadius

        return motorForce
    }

    fun tick(dt: Double): Double {
        // TODO actually set encoder stuff correctly
        pos.x = body.position.get0() * Drivetrain.DriveConstants.TICKS_PER_METER
        pos.y = body.position.get1() * Drivetrain.DriveConstants.TICKS_PER_METER

        val lastHeading = heading;
        heading = body.quaternion.toEuler().get2()

        return heading - lastHeading
    }

}