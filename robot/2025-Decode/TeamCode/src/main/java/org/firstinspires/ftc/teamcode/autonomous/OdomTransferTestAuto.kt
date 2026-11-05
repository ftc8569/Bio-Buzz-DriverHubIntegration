package org.firstinspires.ftc.teamcode.autonomous

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.geometry.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing

@Autonomous(name = "OdomTransferTest", group = "Testing")
class OdomTransferTestAuto : LinearOpMode() {

    @Configurable
    object Config {
        var startX: Double = 72.0       // Pedro X (inches)
        var startY: Double = 72.0       // Pedro Y (inches)
        var startHeadingDeg: Double = 90.0 // Pedro heading (degrees)
        var team: String = "RED"        // RED or BLUE
    }

    override fun runOpMode() {
        val joinedTelemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)

        val robot = Robot(
            HardwareIO(hardwareMap, true), HardwareGamepad(gamepad1), HardwareGamepad(gamepad2),
            HardwareThreadedTelemetry(telemetry), OpModeType.AUTO, hardwareMap
        )
        Robot.curTeam = if (Config.team == "BLUE") Limelight.Team.BLUE else Limelight.Team.RED

        val pathing = Pathing(hardwareMap, robot)
        val startingPose = Pose(Config.startX, Config.startY, Math.toRadians(Config.startHeadingDeg))
        pathing.follower.setStartingPose(startingPose)
        robot.odometry.updatePoseFromAutoPather(startingPose)

        while (opModeInInit()) {
            joinedTelemetry.addData("== Odom Transfer Test ==", "")
            joinedTelemetry.addData("Pedro Start", "(%.1f, %.1f, %.1f deg)".format(
                Config.startX, Config.startY, Config.startHeadingDeg))
            joinedTelemetry.addData("Team", Config.team)
            joinedTelemetry.addData("FTC Odom x (m)", robot.odometry.x)
            joinedTelemetry.addData("FTC Odom y (m)", robot.odometry.y)
            joinedTelemetry.addData("FTC Odom heading (deg)", Math.toDegrees(robot.odometry.heading))
            joinedTelemetry.addData("", "Press Play, then switch to TeleOp")
            joinedTelemetry.update()
        }

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        // No paths - just idle so pathing keeps updating the pose
        while (opModeIsActive()) {
            pathing.follower.update()
            pathing.periodic()
            robot.run()

            val pose = pathing.follower.pose
            joinedTelemetry.addData("== Odom Transfer Test ==", "")
            joinedTelemetry.addData("Pedro Pose", "(%.2f, %.2f, %.1f deg)".format(
                pose.x, pose.y, Math.toDegrees(pose.heading)))
            joinedTelemetry.addData("FTC Odom", "(%.4f m, %.4f m, %.1f deg)".format(
                robot.odometry.x, robot.odometry.y, Math.toDegrees(robot.odometry.heading)))
            joinedTelemetry.addData("Team", Robot.curTeam)
            joinedTelemetry.addData("", "Stop and switch to FCMecDrive")
            joinedTelemetry.update()
        }

        robot.stop()
    }
}
