package org.firstinspires.ftc.test.SimCode.field

import com.arcrobotics.ftclib.geometry.Vector2d
import org.firstinspires.ftc.test.SimCode.SimIO
import org.joml.Vector3d
import org.ode4j.ode.DBody
import org.ode4j.ode.DWorld
import org.ode4j.ode.OdeHelper

enum class ArtifactColor {
    Purple,
    Green
}

class SimArtifact(val startPos: Vector2d, val color: ArtifactColor, val simIo: SimIO, val params: ArtifactParams) {

    var pos = Vector3d(startPos.x, startPos.y, params.radius / 2.0)
    val body = OdeHelper.createBody(simIo.physicsSim.world)
    val bodyGeom = OdeHelper.createSphere(simIo.physicsSim.space, params.radius)

    init {
        val bodyMass = OdeHelper.createMass()
        bodyMass.setSphereTotal(params.mass, params.radius)
        body.mass = bodyMass
        body.setPosition(pos.x, pos.y, params.radius / 2.0)
        body.gravityMode = true
        bodyGeom.body = body
        body.linearDamping = 0.0005
    }

    fun physicsTick() {
//        body.addForce(0.1, 0.0, 0.0)
    }

    fun tick() {
        val newPos = body.position
        pos = Vector3d(newPos.get0(), newPos.get1(), newPos.get2())
    }

    fun destroy() {
        bodyGeom.destroy()
        body.destroy()
    }

}