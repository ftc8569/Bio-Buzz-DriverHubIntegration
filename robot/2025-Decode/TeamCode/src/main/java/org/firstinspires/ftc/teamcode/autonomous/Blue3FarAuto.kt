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
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.LockTurntable
import org.firstinspires.ftc.teamcode.common.subsystems.PickUpShootGroupWithStoppage
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.ShootMotif
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing


@Autonomous(name = "Blue3FarAuto", group = "Competition")
class Blue3FarAuto: LinearOpMode() {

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
        var startingPose = Pose(88.000, 9.500, Math.toRadians(90.0))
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
                    LockTurntable(robot.turntable),
                    RunShooter(robot.shooter)
                ),

            // closest 3 artifacts
            FollowPedroPath(pathing, paths.Path1!!),
            PickUpShootGroupWithStoppage(robot, pathing, paths.Path2!!, paths.Path3!!, paths.Path4!!, paths.Path5!!),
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
        var Path0: PathChain?
        var Path1: PathChain?
        var Path2: PathChain?
        var Path3: PathChain?
        var Path4: PathChain?
        var Path5: PathChain?

        init {
            Path0 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(88.000, 9.500),

                    Pose(88.000, 11.500)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(90.0))

                .build()

            Path1 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(88.000, 11.500),

                    Pose(99.024, 35.828)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(0.0))

                .build()

            Path2 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(99.024, 35.828),

                    Pose(107.110, 35.856)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path3 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(107.110, 35.856),

                    Pose(111.883, 35.746)
                )
            ).setTangentHeadingInterpolation()

                .build()

            Path4 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(111.883, 35.746),

                    Pose(117.129, 35.828)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))

                .build()

            Path5 = follower.pathBuilder().addPath(
                BezierCurve(
                    Pose(117.129, 35.828),
                    Pose(84.836, 39.563),
                    Pose(83.005, 82.189)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))

                .build()
        }
    }
}