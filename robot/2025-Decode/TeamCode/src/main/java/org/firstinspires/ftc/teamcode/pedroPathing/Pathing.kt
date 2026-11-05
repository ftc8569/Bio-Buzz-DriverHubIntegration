package org.firstinspires.ftc.teamcode.pedroPathing

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer
import com.pedropathing.paths.PathChain
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.common.Robot

class Pathing(hardwareMap: HardwareMap, private val robot: Robot): SubsystemBase() {

    val follower = PedroConstants.createFollower(hardwareMap)

    init {
        if (follower.poseTracker.localizer is PinpointLocalizer) {
            (follower.poseTracker.localizer as PinpointLocalizer).recalibrate()
        }
    }

    override fun periodic() {
        follower.update()
        if (follower.pose.x != 0.0 && follower.pose.y != 0.0 && follower.pose.heading != 0.0) {
            robot.odometry.updatePoseFromAutoPather(follower.pose)
        }
    }
}

class FollowPedroPath(private val subsystem: Pathing, private val path: PathChain, private val maxPower: Double = 1.0) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.follower.setMaxPower(maxPower)
        subsystem.follower.followPath(path)
    }

    override fun execute() {
        subsystem.follower.update()
    }

    override fun isFinished(): Boolean {
        return !subsystem.follower.isBusy
    }
}