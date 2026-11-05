package org.firstinspires.ftc.teamcode.utils

import com.pedropathing.geometry.Pose
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import kotlin.math.PI

fun getPedroPoseForTeam(bluePose: Pose, team: Limelight.Team): Pose {
    return if (team == Limelight.Team.BLUE) {
        bluePose
    } else {
        Pose(
            144-bluePose.x,
            bluePose.y,
            PI*0.5 + (bluePose.heading- PI *0.5)*-1.0
        )
    }
}