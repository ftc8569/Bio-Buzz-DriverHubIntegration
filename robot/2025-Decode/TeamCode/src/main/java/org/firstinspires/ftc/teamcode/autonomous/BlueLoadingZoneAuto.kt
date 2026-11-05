package org.firstinspires.ftc.teamcode.autonomous

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import com.pedropathing.paths.PathChain
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.RunIntake
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.SetSpiceRackPos
import org.firstinspires.ftc.teamcode.common.subsystems.ShootMotif
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing


@Autonomous(name = "BlueLoadingZoneAuto", group = "Competition")
class BlueLoadingZoneAuto: LinearOpMode() {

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
        var startingPose = Pose(57.0, 9.00, Math.toRadians(90.0))
        pathing.follower.setStartingPose(startingPose)
        robot.odometry.updatePoseFromAutoPather(startingPose)

        while (opModeInInit()) {}

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        SequentialCommandGroup(
            FollowPedroPath(pathing, paths.path0!!),
            // preload
            ShootMotif(robot.spiceRack)
                .raceWith(
                    RunShooter(robot.shooter)
                ),

            SetSpiceRackPos(robot.spiceRack, 0, true),

            // closest 3 artifacts
            SequentialCommandGroup(
                FollowPedroPath(pathing, paths.path1!!, 0.7),
                WaitCommand(250),
                SetSpiceRackPos(robot.spiceRack, 1, true),
                FollowPedroPath(pathing, paths.path2!!, 0.5),
                WaitCommand(250),
            ).raceWith(RunIntake(robot.intake)),
            SetSpiceRackPos(robot.spiceRack, 0, false),

            FollowPedroPath(pathing, paths.path5!!),

            ShootMotif(robot.spiceRack)
                .raceWith(
                    RunShooter(robot.shooter)
                ),

            FollowPedroPath(pathing, paths.path6!!)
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
        var path0: PathChain?
        var path1: PathChain?
        var path2: PathChain?
        var path5: PathChain?
        var path6: PathChain?

        init {
            path0 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(57.000, 9.000),

                    Pose(57.000, 14.000)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(90.0))

                .build()

            path1 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(57.000, 14.000),

                    Pose(13.218, 18.720)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(90.0), Math.toRadians(205.0))

                .build()

            path2 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(13.218, 18.720),

                    Pose(13.085, 12.863)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(205.0), Math.toRadians(205.0))

                .build()

            path5 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(13.085, 12.863),

                    Pose(58.000, 14.000)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(205.0), Math.toRadians(180.0))

                .build()

            path6 = follower.pathBuilder().addPath(
                BezierLine(
                    Pose(58.000, 14.000),

                    Pose(38.000, 14.000)
                )
            ).setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))

                .build()
        }
    }

}