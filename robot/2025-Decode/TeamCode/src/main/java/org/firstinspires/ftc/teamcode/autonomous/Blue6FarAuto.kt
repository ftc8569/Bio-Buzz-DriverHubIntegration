package org.firstinspires.ftc.teamcode.autonomous

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.bylazar.field.PanelsField
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.geometry.BezierCurve
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import com.pedropathing.paths.PathChain
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.PickUpShootGroupWithStoppage
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.ShootMotif
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing


@Autonomous(name = "Blue6FarAuto", group = "Competition")
class Blue6FarAuto: LinearOpMode() {

    var state: Int = 0

    override fun runOpMode() {
        // Init Start
        val joinedTelemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)

        val robot = Robot(
            HardwareIO(hardwareMap, true), HardwareGamepad(gamepad1), HardwareGamepad(gamepad2),
            HardwareThreadedTelemetry(telemetry), OpModeType.AUTO, hardwareMap
        )
        Robot.curTeam = Limelight.Team.BLUE // idk just trust

        val pathing = Pathing(hardwareMap, robot)
        val paths = Paths(pathing.follower)
        var startingPose = Pose(56.000, 9.500, Math.toRadians(90.0))
        pathing.follower.setStartingPose(startingPose)
        robot.odometry.updatePoseFromAutoPather(startingPose)

        while (opModeInInit()) {}

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        SequentialCommandGroup(
            FollowPedroPath(pathing, paths.Path0!!),
            // preload
            ShootMotif(robot.spiceRack)
            .raceWith(
                RunShooter(robot.shooter)
            ),

            // closest 3 artifacts
            FollowPedroPath(pathing, paths.Path1!!),
            PickUpShootGroupWithStoppage(robot, pathing, paths.Path2!!, paths.Path3!!, paths.Path4!!, paths.Path5!!),

            // middle 3 artifacts
            FollowPedroPath(pathing, paths.Path6!!),
            PickUpShootGroupWithStoppage(robot, pathing, paths.Path7!!, paths.Path8!!, paths.Path9!!, paths.Path10!!),

            // collect farthest 3 artifacts
            FollowPedroPath(pathing, paths.Path11!!),

        ).schedule()

        // Op Mode Start
        while (opModeIsActive()) {
            robot.run()
            joinedTelemetry.addData("Detected Motif", robot.hardware.limelightDetectedMotif())
            joinedTelemetry.addData("Pos x", pathing.follower.pose.x)
            joinedTelemetry.addData("Pos y", pathing.follower.pose.y)
            joinedTelemetry.addData("Pos heading", pathing.follower.pose.heading)
            joinedTelemetry.update()
            PanelsField.field.update()
        }

        // Op Mode End
        robot.stop()
    }

    class Paths(follower: Follower) {
        var Path0: PathChain?
        var Path1: PathChain?
        var Path2: PathChain?
        var Path3: PathChain?
        var Path4: PathChain?
        var Path5: PathChain?
        var Path6: PathChain?
        var Path7: PathChain?
        var Path8: PathChain?
        var Path9: PathChain?
        var Path10: PathChain?
        var Path11: PathChain?
        var Path12: PathChain?
        var Path13: PathChain?
        var Path14: PathChain?
        var Path15: PathChain?

        init {
            Path0 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(56.000, 9.500),

                    Pose(56.000, 11.500)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(90.0))

                .build()

            Path1 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(56.000, 11.500),

                    Pose(44.976, 35.828)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(180.0))

                .build()

            Path2 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(44.976, 35.828),

                    Pose(36.890, 35.856)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path3 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(36.000, 35.856),

                    Pose(32.117, 35.746)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path4 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(32.117, 35.746),

                    Pose(26.871, 35.828)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path5 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(26.871, 35.828),
                    Pose(59.164, 39.563),
                    Pose(62.373, 80.639)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path6 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(62.373, 80.639),

                    Pose(44.005, 60.153)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path7 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(44.005, 60.153),

                    Pose(37.690, 60.100)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path8 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(37.690, 60.100),

                    Pose(32.273, 60.153)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path9 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(32.273, 60.153),

                    Pose(26.593, 60.057)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path10 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(26.593, 60.057),
                    Pose(55.254, 60.579),
                    Pose(59.139, 84.153)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path11 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(59.139, 84.153),

                    Pose(43.091, 84.402)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path12 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(43.091, 84.402),

                    Pose(36.522, 84.402)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path13 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(36.522, 84.402),

                    Pose(32.086, 84.244)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path14 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(32.086, 84.244),

                    Pose(26.598, 84.115)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path15 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(26.598, 84.115),

                    Pose(26.919, 77.364)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(0.0))

                .build()
        }
    }


}