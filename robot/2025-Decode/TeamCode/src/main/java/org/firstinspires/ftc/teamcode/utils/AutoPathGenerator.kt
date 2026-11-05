package org.firstinspires.ftc.teamcode.utils

import com.arcrobotics.ftclib.command.Command
import com.arcrobotics.ftclib.command.ParallelRaceGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.pedropathing.geometry.BezierCurve
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.CollectArtifactAutoPathStopping
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.PickUpShootGroupWithStoppage
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.SetSpiceRackPos
import org.firstinspires.ftc.teamcode.common.subsystems.NewShootMotif
import org.firstinspires.ftc.teamcode.common.subsystems.PrepareMotif
import org.firstinspires.ftc.teamcode.common.subsystems.RunIntake
import org.firstinspires.ftc.teamcode.common.subsystems.TransferArtifact
import org.firstinspires.ftc.teamcode.io.TelemetryIO
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing
import kotlin.math.PI

enum class ShootingZonePreference {
    Closest,
    FarZone,
    GoalZone
}

enum class ExtraArtifactSource {
    RampDescore,
    HumanPlayer
}

data class AutoSettings(
    val rowsToCollect: Int = 3,
    val lastIsPreloadForTeleop: Boolean = true,
    val isFarZone: Boolean = true,
    val endingSpot: Int = 0,
    val shootingZonePreference: ShootingZonePreference = ShootingZonePreference.Closest,
    val curTeam: Limelight.Team = Limelight.Team.BLUE,
    val extraArtifactCount: Int = 0,
    val extraArtifactSource: ExtraArtifactSource = ExtraArtifactSource.RampDescore
)

/**
 * Represents a single path segment as a pair of poses with heading info.
 */
data class PathSegment(
    val start: Pose,
    val end: Pose,
    val startHeading: Double,
    val endHeading: Double,
    val useTangentHeading: Boolean = false,
    val controlPoint: Pose? = null,
    val maxPower: Double = 1.0
)

/**
 * Pure pose/waypoint computation for the auto path — no hardware dependencies.
 */
class AutoPaths(val settings: AutoSettings) {
    val startingPose: Pose

    val preloadSegment: PathSegment
    val artifactRowSegments: MutableList<Array<PathSegment>> = mutableListOf()
    val extraArtifactSegments: MutableList<Array<PathSegment>> = mutableListOf()
    val leaveSegment: PathSegment

    private val farArtifactRowY = 35.6
    private val rowYOffsets = 24.2
    private val closeArtifactRowY = farArtifactRowY+2*rowYOffsets
    private val rowArtifactXOffsets = 5.3
    private val rowPickupStartX = if (settings.isFarZone) { 44.0 } else { 45.0 }
    private val shootingX = 58.0
    private val startingY = if (settings.isFarZone) 10.0 else 133.5
    private val startingX = if (settings.isFarZone) shootingX else 35.0
    private val farZoneShootingY = 14.0
    private val goalZoneShootingY = 87.0
    private val leavePointOffset = 20.0
    private val headingToPickUpArtifacts = Math.toRadians(if (settings.curTeam == Limelight.Team.BLUE) 180.0 else 0.0)
    private val headingToEndAt = Math.toRadians(if (settings.curTeam == Limelight.Team.BLUE) 0.0 else 180.0)
    private val startingHeading = Math.toRadians(if (settings.isFarZone) { 90.0 } else Math.toDegrees(
        PI -headingToPickUpArtifacts))

    private val rampDescorePose = getPedroPoseForTeam(Pose(11.0, 61.0, Math.toRadians(145.0)), settings.curTeam)
    // TODO: Tune HP poses with real coordinates
    private val humanPlayerApproachPose = getPedroPoseForTeam(Pose(10.0, 21.0, Math.toRadians(215.0)), settings.curTeam)
    private val humanPlayerPickupPose = getPedroPoseForTeam(Pose(10.0, 10.0, Math.toRadians(230.0)), settings.curTeam)

    init {
        startingPose = getPedroPoseForTeam(Pose(startingX, startingY, startingHeading), settings.curTeam)
        val farShootingPose = getPedroPoseForTeam(Pose(shootingX, farZoneShootingY), settings.curTeam)
        val goalShootingPose = getPedroPoseForTeam(Pose(shootingX, goalZoneShootingY), settings.curTeam)

        val initialShootingPose = if (settings.isFarZone) farShootingPose else goalShootingPose
        preloadSegment = PathSegment(startingPose, initialShootingPose, startingHeading, if (settings.isFarZone) { Math.toRadians(90.0) } else { headingToPickUpArtifacts })

        var mostRecentEndingPose = if (settings.isFarZone) farShootingPose else goalShootingPose

        // When ramp descore is active, do the 2nd row (index 1) first so we're closer to the ramp
        val rowOrder = if (settings.extraArtifactCount > 0 && settings.extraArtifactSource == ExtraArtifactSource.RampDescore && settings.rowsToCollect >= 2) {
            listOf(1) + (0..<settings.rowsToCollect).filter { it != 1 }
        } else {
            (0..<settings.rowsToCollect).toList()
        }

        for ((execIndex, row) in rowOrder.withIndex()) {
            val isLastRow = execIndex == rowOrder.size - 1

            val rowYValue = if (settings.isFarZone) {
                farArtifactRowY + rowYOffsets * row   // Far zone: rows go UP in Y
            } else {
                closeArtifactRowY - rowYOffsets * row  // Close zone: rows go DOWN in Y
            }
            val poseRowStart = getPedroPoseForTeam(Pose(rowPickupStartX, rowYValue), settings.curTeam)
            val poseRowArtifact1 = getPedroPoseForTeam(Pose(rowPickupStartX - rowArtifactXOffsets * 1, rowYValue), settings.curTeam)
            val poseRowArtifact2 = getPedroPoseForTeam(Pose(rowPickupStartX - rowArtifactXOffsets * 2, rowYValue), settings.curTeam)
            val poseRowArtifact3 = getPedroPoseForTeam(Pose(rowPickupStartX - rowArtifactXOffsets * 3, rowYValue), settings.curTeam)

            val shootingPose = when {
                settings.shootingZonePreference == ShootingZonePreference.GoalZone -> goalShootingPose
                settings.shootingZonePreference == ShootingZonePreference.FarZone -> farShootingPose
                row == 0 && settings.isFarZone -> farShootingPose
                row >= 2 && !settings.isFarZone -> farShootingPose
                else -> goalShootingPose
            }

            var artifactRowPaths = mutableListOf(
                PathSegment(mostRecentEndingPose, poseRowStart, if (execIndex == 0 && settings.isFarZone) {
                    Math.toRadians(90.0) } else { headingToPickUpArtifacts }, headingToPickUpArtifacts),
                PathSegment(poseRowStart, poseRowArtifact1, Math.toRadians(0.0), Math.toRadians(0.0), useTangentHeading = true),
                PathSegment(poseRowArtifact1, poseRowArtifact2, Math.toRadians(0.0), Math.toRadians(0.0), useTangentHeading = true)
            )

            if (!(isLastRow && settings.lastIsPreloadForTeleop)) {
                val controlPoint = if (shootingPose.roughlyEquals(goalShootingPose, 0.1) && settings.isFarZone) Pose(shootingPose.x, poseRowArtifact3.y) else null

                artifactRowPaths.add(PathSegment(poseRowArtifact2, poseRowArtifact3, Math.toRadians(0.0), Math.toRadians(0.0), useTangentHeading = true))
                artifactRowPaths.add(PathSegment(poseRowArtifact3, shootingPose, headingToPickUpArtifacts, headingToPickUpArtifacts, controlPoint = controlPoint))
            } else {
                artifactRowPaths.add(PathSegment(poseRowArtifact2, poseRowArtifact3, headingToPickUpArtifacts, headingToPickUpArtifacts))
            }

            artifactRowSegments.add(artifactRowPaths.toTypedArray())

            mostRecentEndingPose = if (isLastRow && settings.lastIsPreloadForTeleop) {
                poseRowArtifact3
            } else {
                shootingPose
            }

            // After first row, insert extra artifact cycle segments
            if (execIndex == 0 && settings.extraArtifactCount > 0 && settings.rowsToCollect >= 2) {
                for (i in 0..<settings.extraArtifactCount) {
                    when (settings.extraArtifactSource) {
                        ExtraArtifactSource.RampDescore -> {
                            extraArtifactSegments.add(arrayOf(
                                PathSegment(mostRecentEndingPose, rampDescorePose, headingToPickUpArtifacts, rampDescorePose.heading, controlPoint = Pose(mostRecentEndingPose.x, rampDescorePose.y)),
                                PathSegment(rampDescorePose, shootingPose, rampDescorePose.heading, headingToPickUpArtifacts, controlPoint = Pose(shootingPose.x, rampDescorePose.y))
                            ))
                        }
                        ExtraArtifactSource.HumanPlayer -> {
                            extraArtifactSegments.add(arrayOf(
                                PathSegment(mostRecentEndingPose, humanPlayerApproachPose, headingToPickUpArtifacts, humanPlayerApproachPose.heading),
                                PathSegment(humanPlayerApproachPose, humanPlayerPickupPose, humanPlayerApproachPose.heading, humanPlayerPickupPose.heading, maxPower = 0.4),
                                PathSegment(humanPlayerPickupPose, shootingPose, humanPlayerPickupPose.heading, headingToPickUpArtifacts)
                            ))
                        }
                    }
                    mostRecentEndingPose = shootingPose
                }
            }
        }

        val endingPose = Pose(
                mostRecentEndingPose.x + (if (settings.endingSpot == 0) leavePointOffset else 0.0)*(if (settings.curTeam== Limelight.Team.BLUE) -1.0 else 1.0),
                mostRecentEndingPose.y + if (settings.endingSpot == 1) leavePointOffset else 0.0
            )
        val leaveStartHeading = if (settings.rowsToCollect > 0) { headingToPickUpArtifacts } else Math.toRadians(90.0)
        leaveSegment = PathSegment(mostRecentEndingPose, endingPose, leaveStartHeading, leaveStartHeading)
    }

    /**
     * Get all path segments in order (for export).
     */
    fun allSegments(): List<PathSegment> {
        val result = mutableListOf(preloadSegment)
        for ((index, row) in artifactRowSegments.withIndex()) {
            result.addAll(row)
            if (index == 0) {
                for (extraSegs in extraArtifactSegments) {
                    result.addAll(extraSegs)
                }
            }
        }
        result.add(leaveSegment)
        return result
    }
}

/**
 * Build PathChains from AutoPaths using a Follower, then construct the full auto Command.
 */
fun buildAutoCommand(robot: Robot, pathing: Pathing, settings: AutoSettings, telemetryIO: TelemetryIO): Command {
    val autoPaths = AutoPaths(settings)
    val follower = pathing.follower

    pathing.follower.setStartingPose(Pose(autoPaths.startingPose.x, autoPaths.startingPose.y, PI-autoPaths.startingPose.heading))
    robot.odometry.updatePoseFromAutoPather(autoPaths.startingPose)

    data class BuiltPath(val chain: com.pedropathing.paths.PathChain, val maxPower: Double)

    fun buildChain(seg: PathSegment): BuiltPath {
        val path = if (seg.controlPoint != null) {
            BezierCurve(seg.start, seg.controlPoint, seg.end)
        } else {
            BezierLine(seg.start, seg.end)
        }
        val chain = if (seg.useTangentHeading) {
            follower.pathBuilder()
                .addPath(path)
                .setTangentHeadingInterpolation()
                .build()
        } else {
            follower.pathBuilder()
                .addPath(path)
                .setLinearHeadingInterpolation(seg.startHeading, seg.endHeading)
                .build()
        }
        return BuiltPath(chain, seg.maxPower)
    }

    fun followPath(seg: PathSegment): FollowPedroPath {
        val built = buildChain(seg)
        return FollowPedroPath(pathing, built.chain, built.maxPower)
    }

    val commands = mutableListOf<Command>(
        ParallelRaceGroup(
            SequentialCommandGroup(
                followPath(autoPaths.preloadSegment).alongWith(
                    PrepareMotif(robot.spiceRack)),
                NewShootMotif(robot.spiceRack),
            ),
            RunShooter(robot.shooter),
        )
    )

    val totalRows = autoPaths.artifactRowSegments.size
    for (execIndex in 0..<totalRows) {
        val segs = autoPaths.artifactRowSegments[execIndex]
        val built = segs.map { buildChain(it) }

        commands.add(FollowPedroPath(pathing, built[0].chain, built[0].maxPower))//.alongWith(SetSpiceRackPos(robot.spiceRack, 2, true)))
        if (execIndex + 1 == totalRows && settings.lastIsPreloadForTeleop) {
            commands.add(CollectArtifactAutoPathStopping(robot, pathing, built[1].chain, built[2].chain, built[3].chain))
        } else {
            commands.add(PickUpShootGroupWithStoppage(robot, pathing, built[1].chain, built[2].chain, built[3].chain, built[4].chain))
        }

        // After first row, run extra artifact cycles
        if (execIndex == 0 && autoPaths.extraArtifactSegments.isNotEmpty()) {
            for (extraSegs in autoPaths.extraArtifactSegments) {
                when (settings.extraArtifactSource) {
                    ExtraArtifactSource.RampDescore -> {
                        // extraSegs[0] = path to ramp descore point
                        // extraSegs[1] = path from ramp back to shooting zone
                        commands.add(
                            SequentialCommandGroup(
                                followPath(extraSegs[0]),
                                WaitCommand(2500),
                            ).raceWith(RunIntake(robot.intake)).withTimeout(8000)
                        )
                        commands.add(followPath(extraSegs[1]))
                        // TODO: Add shooting command after returning from ramp descore
                    }
                    ExtraArtifactSource.HumanPlayer -> {
                        // extraSegs[0] = path to HP approach
                        // extraSegs[1] = slow creep to HP pickup (with intake)
                        // extraSegs[2] = path back to shooting zone
                        commands.add(followPath(extraSegs[0]))
                        commands.add(
                            followPath(extraSegs[1])
                                .raceWith(RunIntake(robot.intake))
                        )
                        commands.add(followPath(extraSegs[2]))
                        // TODO: Add shooting command after returning from HP
                    }
                }
            }
        }
    }

    commands.add(followPath(autoPaths.leaveSegment))

    return SequentialCommandGroup(*commands.toTypedArray())
}
