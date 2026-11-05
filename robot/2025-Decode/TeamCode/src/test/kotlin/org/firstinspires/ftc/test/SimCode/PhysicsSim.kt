package org.firstinspires.ftc.test.SimCode

import org.ode4j.ode.DContactBuffer
import org.ode4j.ode.DGeom.DNearCallback
import org.ode4j.ode.DJointGroup
import org.ode4j.ode.DSpace
import org.ode4j.ode.DWorld
import org.ode4j.ode.OdeHelper
import org.ode4j.ode.internal.Common


class PhysicsSim {

    val world: DWorld
    val space: DSpace
    val contacts: DJointGroup

    init {
        OdeHelper.initODE2(0)
        world = OdeHelper.createWorld()
        world.setGravity(0.0, 0.0, -9.81)

        space = OdeHelper.createHashSpace()
        contacts = OdeHelper.createJointGroup()
    }

    fun tickPhysics(dt: Double) {
        space.collide(contacts, DNearCallback { data, g1, g2 ->

            val MAX_CONTACTS = 16

            // Contact buffer = automatic geom buffer + DContact array
            val cb = DContactBuffer(MAX_CONTACTS)

            // Perform collision
            val num = OdeHelper.collide(g1, g2, MAX_CONTACTS, cb.geomBuffer)

            if (num > 0) {
                val c = cb[0]     // first contact
                c.surface.mode = 12288 + 4 + 16 // dContactApprox1
                c.surface.mu = 0.4

                val j = OdeHelper.createContactJoint(world, contacts, c)
                j.attach(g1!!.body, g2!!.body)
            }
        })

        world.step(dt)

        contacts.empty()
    }



}