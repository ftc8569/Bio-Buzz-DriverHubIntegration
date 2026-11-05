package org.firstinspires.ftc.teamcode.autonomous

import com.arcrobotics.ftclib.command.SequentialCommandGroup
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
import org.firstinspires.ftc.teamcode.common.subsystems.CollectArtifactAutoPathStopping
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.PickUpShootGroupWithStoppage
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.ShootMotif
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing


@Autonomous(name = "Blue9CloseAuto", group = "Competition")
class Blue9CloseAuto: LinearOpMode() {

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
        var startingPose = Pose(15.968, 113.783, Math.toRadians(270.0))
        pathing.follower.setStartingPose(startingPose)
        robot.odometry.updatePoseFromAutoPather(startingPose)

        while (opModeInInit()) {}

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        SequentialCommandGroup(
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
            CollectArtifactAutoPathStopping(robot, pathing, paths.Path12!!, paths.Path13!!, paths.Path14!!),

            // get leave
            FollowPedroPath(pathing, paths.Path15!!),

            ).schedule()

        // Op Mode Start
        while (opModeIsActive()) {
            robot.run()
            joinedTelemetry.addData("Detected Motif", robot.hardware.limelightDetectedMotif())
            joinedTelemetry.update()
        }

        // Op Mode End
        robot.stop()
    }

    class Paths(follower: Follower) {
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
            Path1 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(15.968, 113.783),
                    Pose(41.420, 113.817),
                    Pose(44.991, 82.923)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(-90.0), Math.toRadians(180.0))

                .build()

            Path2 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(44.991, 82.923),

                    Pose(37.250, 83.046)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path3 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(37.250, 83.046),

                    Pose(32.064, 82.984)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path4 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(32.064, 82.984),

                    Pose(26.750, 83.219)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path5 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(26.750, 83.219),
                    Pose(36.418, 89.302),
                    Pose(46.858, 95.642)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(182.0))

                .build()

            Path6 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(46.858, 95.642),

                    Pose(46.933, 59.613)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path7 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(46.933, 59.613),

                    Pose(36.924, 59.722)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path8 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(36.924, 59.722),

                    Pose(30.559, 59.634)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path9 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(30.559, 59.634),

                    Pose(25.206, 59.673)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path10 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(25.206, 59.673),
                    Pose(42.255, 69.998),
                    Pose(61.301, 80.999)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(-180.0), Math.toRadians(-180.0))

                .build()

            Path11 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(61.301, 80.999),

                    Pose(45.624, 35.440)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(182.0))

                .build()

            Path12 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(45.624, 35.440),

                    Pose(36.630, 35.464)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path13 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(36.630, 35.464),

                    Pose(31.426, 35.468)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path14 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(31.426, 35.468),

                    Pose(26.601, 35.403)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()

            Path15 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(26.601, 35.403),

                    Pose(26.684, 42.389)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(0.0))

                .build()
        }
    }


}