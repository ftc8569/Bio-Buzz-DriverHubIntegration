package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.controller.PIDFController
import com.bylazar.configurables.annotations.Configurable
import com.bylazar.field.PanelsField
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Turntable.TurntableConstants
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.utils.Tuple
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import kotlin.math.PI
import kotlin.math.absoluteValue
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sign
import kotlin.math.sin

class Turntable(val robot: Robot) : SubsystemBase() {
    companion object {
        var savedRotationWrapOffset: Double = 0.0

    }

    @Configurable
    object TurntableConstants {
        var ROUGH_ANGLING_PID = PIDFCoefficients(0.35, 0.0, 0.02, 0.010)//(0.35, 0.35, 0.01, 0.005)//0.0015)//PIDFCoefficients(1.273, 0.0, 0.048, 0.00016)  // Radians to power
        var FINE_ANGLING_PID = PIDFCoefficients(0.6, 1.2, 0.02, 0.0)  // Radians to power
        val TICKS_PER_REVOLUTION = 38398.0  //1810.0

        // Tag-based tracking constants
        var TAG_STALE_MS = 150L  // Tag data older than this is considered stale
        var ROUGH_THRESHOLD_RAD = Math.toRadians(10.0)  // Switch to fine tracking when within this
        var MAX_TURRET_POWER = 0.7  // Limit turret speed to allow limelight to keep up
        var FINE_MAX_POWER = 0.4  // Even slower for fine adjustments

        // Goal AprilTag IDs
        val BLUE_GOAL_TAG_ID = 20
        val RED_GOAL_TAG_ID = 24

        // Offset learning - learn correction from fine tracking to apply during rough tracking
        var OFFSET_LEARNING_RATE = 0.1  // How fast to learn offset (0-1, higher = faster)
        var OFFSET_UPDATE_THRESHOLD_RAD = 0.05  // Only update offset when tag is nearly centered (~3 degrees)
        var MAX_HEADING_CHANGE_FOR_OFFSET = 0.05  // Max heading change (rad/loop) to allow offset learning
    }


    @Configurable
    object TurntableLimits {
        var MAX_RAD = PI   // -180 degrees
        var MIN_RAD = -9.0 * PI / 16.0    // 101.25 degrees
        //TODO: Get the actual limits
    }


    // angle locking stuff
    val odometry = robot.odometry
    var turntableHeading = odometry.heading
    val hardware = robot.hardware
    val telemetry = robot.telemetry
    private var rotationWrapOffset = 0.0
    private var lastRawRotation = 0.0
    var rawRotation = hardware.turntablePos() / TurntableConstants.TICKS_PER_REVOLUTION * 2 * PI

    var customTargetPos = false
    var targetPos: Tuple<Double, Double> = Tuple(0.0, 0.0)

    // Tag tracking state
    var lastGoalTagXRadians: Double? = null  // Stored in radians
    var lastGoalTagTimestamp: Long = 0L
    var rotationAtLastTagUpdate: Double = 0.0  // Turret rotation when tag was last seen
    var headingAtLastTagUpdate: Double = 0.0  // Robot heading when tag was last seen
    var isUsingFineTracking = false
    var isInDeadzone = false
    var isTurntableEnabled = false

    var isAngledCorrectly = false

    // Get the goal tag ID based on current team
    fun getGoalTagId(): Int {
        return if (Robot.curTeam == Limelight.Team.RED) {
            TurntableConstants.RED_GOAL_TAG_ID
        } else {
            TurntableConstants.BLUE_GOAL_TAG_ID
        }
    }

    // Estimate current tag position based on turret AND robot movement since last update
    // This compensates for the ~30Hz Limelight vs ~100Hz control loop
    fun getEstimatedTagXRadians(): Double? {
        val lastX = lastGoalTagXRadians ?: return null
        val rotationDelta = rawRotation - rotationAtLastTagUpdate
        val headingDelta = odometry.heading - headingAtLastTagUpdate

        // Compensate for both turret rotation AND robot heading change
        // Both are in radians; tag moves opposite direction in camera view
        return lastX - rotationDelta - headingDelta
    }

    // Check if the goal tag is visible and update tracking state
    fun updateGoalTagTracking() {
        val tags = hardware.yoinkCurrentLimelightTags()
        val goalTagId = getGoalTagId()

        if (tags != null) {
            val goalTag = tags.find { it.fiducialId.toInt() == goalTagId }
            if (goalTag != null) {
                // Convert degrees to radians and store
                lastGoalTagXRadians = Math.toRadians(goalTag.targetXDegrees)
                lastGoalTagTimestamp = System.currentTimeMillis()
                rotationAtLastTagUpdate = rawRotation  // Snapshot turret position
                headingAtLastTagUpdate = odometry.heading  // Snapshot robot heading
            }
        }
    }

    // Check if tag data is fresh enough to use
    fun isTagDataFresh(): Boolean {
        return (System.currentTimeMillis() - lastGoalTagTimestamp) < TurntableConstants.TAG_STALE_MS
    }

    init {
        if (Robot.isComingFromAuto) {
            rotationWrapOffset = savedRotationWrapOffset
        }
    }

    var lastTime = System.nanoTime()
    var speed = 0.0

    override fun periodic() {
        val newTime = System.nanoTime()
        val dt = (newTime-lastTime)/1.0e9
        lastTime = newTime

        if(!customTargetPos) targetPos = Tuple(if (robot.type == OpModeType.AUTO) { -69.0 } else { -63.0 }, 67.0 * (if (Robot.curTeam == Limelight.Team.RED) 1.0 else -1.0))

        rawRotation =
            hardware.turntablePos() / TurntableConstants.TICKS_PER_REVOLUTION * 2 * PI

        telemetry.addData("Rots", hardware.turntablePos())

        // Detect boundary crossing
        if (lastRawRotation <= TurntableLimits.MAX_RAD &&
            rawRotation > TurntableLimits.MAX_RAD) {
            rotationWrapOffset -= 2 * PI
        }

        if (lastRawRotation >= TurntableLimits.MIN_RAD &&
            rawRotation < TurntableLimits.MIN_RAD) {
            rotationWrapOffset += 2 * PI
        }


        speed = (rawRotation-lastRawRotation) / dt
        lastRawRotation = rawRotation
        savedRotationWrapOffset = rotationWrapOffset
        turntableHeading = rawRotation + odometry.heading
        robot.hardware.setLimelightYaw(Math.toDegrees(normalizeAngle(turntableHeading)))

        // Update tag tracking
        updateGoalTagTracking()

        // Draw white line showing turret pointing direction
        val robotXIn = odometry.x * 39.37
        val robotYIn = odometry.y * 39.37
        PanelsField.field.moveCursor(robotXIn, robotYIn)
        PanelsField.field.setStyle("white", "white", 1.0)
        PanelsField.field.line(robotXIn + 20 * cos(turntableHeading), robotYIn + 20 * sin(turntableHeading))

        telemetry.addData("Turntable Exec ms", (System.nanoTime() - newTime) / 1e6, TelemetryGroups.TURNTABLE)
    }
}

class LockTurntable(private val subsystem: Turntable) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    // PID for rough tracking (odometry-based, radians to power)
    private var roughPID: PIDFController = PIDFController(
        TurntableConstants.ROUGH_ANGLING_PID.p,
        TurntableConstants.ROUGH_ANGLING_PID.i,
        TurntableConstants.ROUGH_ANGLING_PID.d,
        0.0
    )

    // PID for fine tracking (tag-based, targets radians from center)
    private var finePID: PIDFController = PIDFController(
        TurntableConstants.FINE_ANGLING_PID.p,
        TurntableConstants.FINE_ANGLING_PID.i,
        TurntableConstants.FINE_ANGLING_PID.d,
        TurntableConstants.FINE_ANGLING_PID.f,
    )

    // PID component tracking for telemetry
    private var lastError = 0.0
    private var errorIntegral = 0.0
    private var lastTime = System.nanoTime()
    private var pContrib = 0.0
    private var iContrib = 0.0
    private var dContrib = 0.0

    override fun initialize() {
        subsystem.isTurntableEnabled = true
        roughPID.reset()
        lastError = 0.0
        errorIntegral = 0.0
        lastTime = System.nanoTime()
    }

    override fun execute() {
        val autoCorrectionMultiplier = if (subsystem.robot.type == OpModeType.AUTO && subsystem.robot.shooter.distanceFromGoal < 3.0) { 0.75 } else { 1.0 }

        // Update PIDs with configurable values
        roughPID.setPIDF(
            TurntableConstants.ROUGH_ANGLING_PID.p * 12.0/subsystem.robot.hardware.getHubVoltage().coerceAtLeast(1.0) * autoCorrectionMultiplier,
            TurntableConstants.ROUGH_ANGLING_PID.i * 12.0/subsystem.robot.hardware.getHubVoltage().coerceAtLeast(1.0) * autoCorrectionMultiplier,
            TurntableConstants.ROUGH_ANGLING_PID.d * 12.0/subsystem.robot.hardware.getHubVoltage().coerceAtLeast(1.0) * autoCorrectionMultiplier,
            0.0  // F must be 0 for position PID; static friction handled separately below
        )
        finePID.setPIDF(
            TurntableConstants.FINE_ANGLING_PID.p * (12.0/subsystem.robot.hardware.getHubVoltage()).coerceAtLeast(1.0) * autoCorrectionMultiplier,
            TurntableConstants.FINE_ANGLING_PID.i * (12.0/subsystem.robot.hardware.getHubVoltage()).coerceAtLeast(1.0) * autoCorrectionMultiplier,
            TurntableConstants.FINE_ANGLING_PID.d * (12.0/subsystem.robot.hardware.getHubVoltage()).coerceAtLeast(1.0) * autoCorrectionMultiplier,
            0.0
        )

        // Draw target on field
        PanelsField.field.moveCursor(subsystem.targetPos.x, subsystem.targetPos.y)
        PanelsField.field.setStyle("red", "red", 1.0)
        PanelsField.field.circle(0.75)

        // Calculate rough target angle (always computed as fallback)
        val robotXInches = subsystem.odometry.x * 39.37
        val robotYInches = subsystem.odometry.y * 39.37
        val fieldAngle = normalizeAngle(atan2((subsystem.targetPos.y - robotYInches), (subsystem.targetPos.x - robotXInches)))

        // Draw orange line showing turntable target angle
        var roughTargetAngle = fieldAngle
        roughTargetAngle -= subsystem.odometry.heading
//        roughTargetAngle -= Constants.ShooterConstants.moveWhileShootingLookAhead*subsystem.robot.hardware.pinpointGetVel().getHeading(AngleUnit.RADIANS)

        // normalize target angle to turntable limits
        while (roughTargetAngle > Turntable.TurntableLimits.MAX_RAD) roughTargetAngle -= 2 * PI
        while (roughTargetAngle < Turntable.TurntableLimits.MIN_RAD) roughTargetAngle += 2 * PI

        var rotationPower: Double

        // Compute PID component contributions
        val error = roughTargetAngle - subsystem.rawRotation
        val now = System.nanoTime()
        val dt = (now - lastTime) / 1.0e9
        lastTime = now

        // Enforce turret rotation limits to prevent cable tangling
        if (roughTargetAngle >= Turntable.TurntableLimits.MAX_RAD || roughTargetAngle <= Turntable.TurntableLimits.MIN_RAD) {
            rotationPower = 0.0
            subsystem.isInDeadzone = true
            subsystem.isAngledCorrectly = false
            subsystem.isUsingFineTracking = false
            errorIntegral = 0.0
        } else {
            subsystem.isInDeadzone = false
            val errorAbs = error.absoluteValue
            subsystem.isAngledCorrectly = errorAbs < 0.1 * PI

            if (dt > 0) {
                errorIntegral += error * dt
            }
            val derivative = if (dt > 0) (error - lastError) / dt else 0.0

            if (errorAbs < TurntableConstants.ROUGH_THRESHOLD_RAD) {
                // Fine tracking: within threshold, use fine PID for precision
                if (!subsystem.isUsingFineTracking) {
                    finePID.reset()
                    errorIntegral = 0.0
                    subsystem.isUsingFineTracking = true
                }
                roughPID.reset()
                rotationPower = finePID.calculate(subsystem.rawRotation, roughTargetAngle)
                    .coerceIn(-TurntableConstants.FINE_MAX_POWER, TurntableConstants.FINE_MAX_POWER)

                pContrib = TurntableConstants.FINE_ANGLING_PID.p * error
                iContrib = TurntableConstants.FINE_ANGLING_PID.i * errorIntegral
                dContrib = TurntableConstants.FINE_ANGLING_PID.d * derivative
            } else {
                // Rough tracking: far from target, use rough PID for speed
                if (subsystem.isUsingFineTracking) {
                    roughPID.reset()
                    errorIntegral = 0.0
                    subsystem.isUsingFineTracking = false
                }
                finePID.reset()
                rotationPower = roughPID.calculate(subsystem.rawRotation, roughTargetAngle)
                    .coerceIn(-TurntableConstants.MAX_TURRET_POWER, TurntableConstants.MAX_TURRET_POWER)

                val voltScale = 12.0 / subsystem.robot.hardware.getHubVoltage()
                pContrib = TurntableConstants.ROUGH_ANGLING_PID.p * voltScale * error
                iContrib = TurntableConstants.ROUGH_ANGLING_PID.i * voltScale * errorIntegral
                dContrib = TurntableConstants.ROUGH_ANGLING_PID.d * voltScale * derivative

                // Static friction compensation
                if (rotationPower > 0.0) {
                    rotationPower += TurntableConstants.ROUGH_ANGLING_PID.f * (12.0/subsystem.robot.hardware.getHubVoltage()).coerceAtLeast(1.0) * autoCorrectionMultiplier
                } else if (rotationPower < 0.0) {
                    rotationPower -= TurntableConstants.ROUGH_ANGLING_PID.f * (12.0/subsystem.robot.hardware.getHubVoltage()).coerceAtLeast(1.0) * autoCorrectionMultiplier //* (1.0 + (subsystem.robot.hardware.shooterRPM() / 6000.0).coerceIn(0.0, 1.0))
                }
            }
        }

        lastError = error

        // Telemetry
        subsystem.telemetry.addData("Turret Power", rotationPower, TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("Rough Target (rad)", roughTargetAngle, TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("Raw Rotation", subsystem.rawRotation, TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT Robot Pos (in)", "(${String.format("%.1f", robotXInches)}, ${String.format("%.1f", robotYInches)})", TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT Goal Pos (in)", "(${String.format("%.1f", subsystem.targetPos.x)}, ${String.format("%.1f", subsystem.targetPos.y)})", TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT Field Angle (deg)", String.format("%.1f", Math.toDegrees(fieldAngle)), TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT Heading (deg)", String.format("%.1f", Math.toDegrees(subsystem.odometry.heading)), TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT Tracking", if (subsystem.isUsingFineTracking) "FINE" else "ROUGH", TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT P contrib", String.format("%.4f", pContrib), TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT I contrib", String.format("%.4f", iContrib), TelemetryGroups.TURNTABLE)
        subsystem.telemetry.addData("TT D contrib", String.format("%.4f", dContrib), TelemetryGroups.TURNTABLE)

        // Apply power
        subsystem.hardware.turntable = rotationPower
    }

    override fun end(interrupted: Boolean) {
        subsystem.hardware.turntable = 0.0
        subsystem.isTurntableEnabled = false
        subsystem.isAngledCorrectly = false
    }
}
