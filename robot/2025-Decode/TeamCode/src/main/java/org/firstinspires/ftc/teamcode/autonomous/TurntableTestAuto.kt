package org.firstinspires.ftc.teamcode.autonomous

import com.bylazar.field.PanelsField
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.geometry.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.LockTurntable
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing

@Autonomous(name = "TurntableTestAuto", group = "Testing")
class TurntableTestAuto : LinearOpMode() {

    override fun runOpMode() {
        val joinedTelemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)

        val robot = Robot(
            HardwareIO(hardwareMap, true), HardwareGamepad(gamepad1), HardwareGamepad(gamepad2),
            HardwareThreadedTelemetry(telemetry), OpModeType.AUTO, hardwareMap
        )
        Robot.curTeam = Limelight.Team.BLUE

        val pathing = Pathing(hardwareMap, robot)
        val startingPose = Pose(72.0, 72.0, Math.toRadians(90.0))
        pathing.follower.setStartingPose(startingPose)
        robot.odometry.updatePoseFromAutoPather(startingPose)

        while (opModeInInit()) {}

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        LockTurntable(robot.turntable).schedule()

        while (opModeIsActive()) {
            pathing.follower.update()
            pathing.periodic()
            robot.run()

            val pose = pathing.follower.pose
            joinedTelemetry.addData("Pedro Pose", "(%.2f, %.2f, %.1f deg)".format(
                pose.x, pose.y, Math.toDegrees(pose.heading)))
            joinedTelemetry.addData("Turntable Rotation (rad)", robot.turntable.rawRotation)
            joinedTelemetry.addData("Fine Tracking", robot.turntable.isUsingFineTracking)
            joinedTelemetry.update()
            PanelsField.field.update()
        }

        robot.stop()
    }
}
