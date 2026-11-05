package org.firstinspires.ftc.test.SimCode.field

import com.sun.tools.javac.util.List
import org.firstinspires.ftc.teamcode.utils.Pose2d
import org.firstinspires.ftc.test.SimCode.SimIO
import org.joml.Vector2d
import org.joml.Vector3d
import org.joml.Vector4d
import org.ode4j.ode.DWorld
import org.ode4j.ode.OdeConstants
import org.ode4j.ode.OdeHelper
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.sin

class Field(simIO: SimIO, val artifacts: MutableList<SimArtifact>) {

    val floor = OdeHelper.createPlane(simIO.physicsSim.space,
        0.0, 0.0, 1.0, 0.0)
    val wallFrontGeom = OdeHelper.createBox(simIO.physicsSim.space, 3.66, 0.05, 0.2)
    val wallBackGeom = OdeHelper.createBox(simIO.physicsSim.space, 3.66, 0.05, 0.2)
    val wallLeftGeom = OdeHelper.createBox(simIO.physicsSim.space, 0.05, 3.66, 0.2)
    val wallRightGeom = OdeHelper.createBox(simIO.physicsSim.space, 0.05, 3.66, 0.2)

    init {
        floor.body = null

        wallFrontGeom.setPosition(0.0, -1.855, 0.1)
        wallBackGeom.setPosition(0.0, 1.855, 0.1)
        wallLeftGeom.setPosition(-1.855, 0.0, 0.1)
        wallRightGeom.setPosition(1.855, 0.0, 0.1)
    }

    fun getVisualizationData(): DoubleArray {
        val artifactData: MutableList<Vector4d> = mutableListOf()

        for (artifact in artifacts) {
            artifactData.add(Vector4d(
                -artifact.pos.x,
                -artifact.pos.y,
                artifact.pos.z,
                if (artifact.color == ArtifactColor.Purple) { 0.0 } else { 1.0 }
            ))
        }

        var compressedArtifactData = mutableListOf(artifactData.size * 4.0)

        for (artifact in artifactData) {
            compressedArtifactData.add(-artifact.x);
            compressedArtifactData.add(-artifact.y);
            compressedArtifactData.add(artifact.z);
            compressedArtifactData.add(artifact.w);
        }

        return compressedArtifactData.toDoubleArray()
    }

    fun getOverlappingArtifactsOfRect(rectPose2d: Pose2d, rectDim: Vector2d): MutableList<SimArtifact> {
        var overlappingArtifacts: MutableList<SimArtifact> = mutableListOf();
        println(rectPose2d)
        for (artifact in artifacts) {
            val posRelToCenter = Vector2d(artifact.pos.x - rectPose2d.v.x, artifact.pos.y - rectPose2d.v.y);
            val posToRectAxes = Vector2d(
                posRelToCenter.x * cos(-rectPose2d.rot) - posRelToCenter.y * sin(-rectPose2d.rot),
                posRelToCenter.x * sin(-rectPose2d.rot) + posRelToCenter.y * cos(-rectPose2d.rot)
            )
            if (
                posToRectAxes.x.absoluteValue <= rectDim.y() / 2.0 &&
                posToRectAxes.y.absoluteValue <= rectDim.x() / 2.0
            ) {
                overlappingArtifacts.add(artifact)
            }
        }
        return overlappingArtifacts
    }

    fun removeArtifacts(artifactsToRemove: MutableList<SimArtifact>) {
        for (artifact in artifactsToRemove) {
            artifact.destroy()
            artifacts.remove(artifact)
        }
    }

    fun physicsTick() {
        for (artifact in artifacts) {
            artifact.physicsTick()
        }
    }

    fun tick() {
        for (artifact in artifacts) {
            artifact.tick()
        }
    }

}