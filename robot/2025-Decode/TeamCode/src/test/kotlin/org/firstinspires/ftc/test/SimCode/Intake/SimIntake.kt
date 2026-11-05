package org.firstinspires.ftc.test.SimCode.Intake

import org.firstinspires.ftc.teamcode.common.subsystems.Drivetrain
import org.firstinspires.ftc.teamcode.utils.Pose2d
import org.firstinspires.ftc.test.SimCode.SimIO
import org.joml.Vector2d
import kotlin.math.PI
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.sign
import kotlin.math.sin

class SimIntake(val simIO: SimIO, val params: IntakeParams) {

    private val resistance = 12.0 / params.stallCurrent
    private val freeSpeedRad = params.freeSpeed * 2 * PI / 60.0;
    private val kv = freeSpeedRad / (12.0 - params.stallCurrent * resistance)
    private val kt = params.stallTorque / params.stallCurrent

    private var vel: Double = 0.0

    fun getIntakeRPM(): Double {
        return vel * 60.0 / (2 * Math.PI);
    }

    fun tick(dt: Double, power: Double) {
        val current = (power*12.0 - vel / kv) / resistance;

        val torque = current * kt;

        val frictionTorque = sign(vel) * params.frictionCoeff

        val netTorque = torque - frictionTorque

        val alpha = netTorque / params.inertia;

        val new_vel = vel + alpha*dt

        if (frictionTorque.absoluteValue > torque.absoluteValue && new_vel.sign != vel.sign) {
            vel = 0.0
        } else {
            vel += alpha*dt
        }

        if (getIntakeRPM() > 800.0) {
            val overlappingArtifacts = simIO.field.getOverlappingArtifactsOfRect(
                Pose2d(
                    simIO.mecanumSim.pos.x / Drivetrain.DriveConstants.TICKS_PER_METER - 0.2 * sin(simIO.mecanumSim.heading),
                    simIO.mecanumSim.pos.y / Drivetrain.DriveConstants.TICKS_PER_METER + 0.2 * cos(simIO.mecanumSim.heading),
                    simIO.mecanumSim.heading
                ),
                Vector2d(0.3, 0.06)
            )
            simIO.field.removeArtifacts(overlappingArtifacts)
        }
    }
}