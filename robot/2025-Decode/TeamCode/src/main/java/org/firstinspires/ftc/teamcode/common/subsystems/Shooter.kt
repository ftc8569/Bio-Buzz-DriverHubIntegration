package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.controller.PIDFController
import com.arcrobotics.ftclib.kotlin.extensions.util.clamp
import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.RobotIO
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.io.TelemetryIO
import kotlin.math.absoluteValue
import kotlin.math.pow
import kotlin.math.sqrt

// Shooter RPM = 102.14973x^2 + 81.22682x + 2739.19625 (x is distance from goal in meters)
// Shooter Angle = 1.33767(0.352965)^x (x is distance from goal in meters)
// https://www.desmos.com/calculator/kr66tn2bsp

class Shooter(val robot: Robot) : SubsystemBase() {
    val hardware: RobotIO = robot.hardware
    val odometry: Odometry = robot.odometry
    val telemetry: TelemetryIO = robot.telemetry

    var manualEnabled = false
    var manualTargetRpm: Double = 4000.0
    var manualHoodTarget: Double = 0.5

    var targetRPM: Double = 0.0
    var targetHood: Double = 0.4

    var isRunning: Boolean = false
    var isUpToSpeed: Boolean = true

    var idleMode = robot.type == OpModeType.AUTO //true

    fun toggleIdleMode() {
        idleMode = !idleMode
    }

    val goalX = Constants.FieldConstants.goalX
    var goalY = if (Robot.curTeam == Limelight.Team.BLUE) { -1.0 } else { 1.0 } * Constants.FieldConstants.goalY

    init {
        hardware.hood = 0.05
    }

    fun toggleManual() {
        if (manualEnabled) manualEnabled = false
        else manualEnabled = true
    }

    fun increaseManualRpm(){
        if (manualTargetRpm <= 6000* Constants.ShooterConstants.gearRatio) manualTargetRpm += 50*2.5
    }

    fun increaseHoodAngle() {
        manualHoodTarget = (manualHoodTarget - 0.05).clamp(Constants.ShooterConstants.hoodFullUp, Constants.ShooterConstants.hoodFullDown)
    }

    fun decreaseHoodAngle() {
        manualHoodTarget = (manualHoodTarget + 0.05).clamp(Constants.ShooterConstants.hoodFullUp, Constants.ShooterConstants.hoodFullDown)
    }

    fun decreaseManualRpm(){
        if (manualTargetRpm >= 250* Constants.ShooterConstants.gearRatio) manualTargetRpm -= 50*2.5
    }

    var distanceFromGoal = 0.0

    override fun periodic() {
        val start = System.nanoTime()

        telemetry.addData("Manual RPM", manualTargetRpm, TelemetryGroups.SHOOTER);
        telemetry.addData("Hood Angle", manualHoodTarget, TelemetryGroups.SHOOTER)
        telemetry.addData("Manual RPM Active", manualEnabled, TelemetryGroups.SHOOTER);

        val xDist = odometry.x
        val yDist = if (Robot.curTeam == Limelight.Team.BLUE) { 1.0 } else { -1.0 } * odometry.y

        var d = sqrt(((-65/39.37) - xDist).pow(2.0) + ((-65/39.37) - yDist).pow(2.0))

        distanceFromGoal = d

        telemetry.addData("Distance from Goal", d, TelemetryGroups.SHOOTER)

        pidController.p = PIDConstants.SHOOTER_PID.p
        pidController.i = PIDConstants.SHOOTER_PID.i
        pidController.d = PIDConstants.SHOOTER_PID.d
        pidController.f = PIDConstants.SHOOTER_PID.f

        val actualRPM = hardware.shooterRPM() * Constants.ShooterConstants.gearRatio

        telemetry.addData("Actual RPM", actualRPM, TelemetryGroups.SHOOTER)
        telemetry.addData("Target RPM", targetRPM, TelemetryGroups.SHOOTER)

        val output = pidController.calculate(actualRPM,  if (isRunning) { targetRPM } else if (idleMode) { Constants.ShooterConstants.idleRPM } else { 0.0 }).coerceIn(-1.0, 1.0)

        telemetry.addData("Idling", idleMode)
        telemetry.addData("Shooter Power", output)

        // less than 3% RPM Error
        isUpToSpeed = (actualRPM - targetRPM).absoluteValue / targetRPM > 0.03
        telemetry.addData("Is Up to Speed", isUpToSpeed)

        if (isRunning || idleMode) {
            hardware.shooterMain = output
            hardware.shooterSecondary = output

            if (!idleMode) {
                // adjust hood based on shooter testing data
                val rpmDifference = actualRPM - targetRPM
                val hoodOffset = rpmDifference * -0.0004

                hardware.hood = (targetHood + hoodOffset).clamp(
                    Constants.ShooterConstants.hoodFullUp,
                    Constants.ShooterConstants.hoodFullDown
                )
            }
        } else {
            hardware.shooterMain = 0.0
            hardware.shooterSecondary = 0.0
        }

        telemetry.addData("Shooter Exec ms", (System.nanoTime() - start) / 1e6, TelemetryGroups.SHOOTER)
    }

    @Configurable
    object PIDConstants {
        // TODO: Tune this PID
        // Information for feedforward needed at different voltages (while the shooter is running, at around 4200 RPM)
        // at 13.34 v running - 0.000192 f
        // at 12.96 v running - 0.000196 f
        // at 12.81 v running - 0.000199 f
        // at 12.73 v running - 0.000202 f
        // at 12.35 v running - 0.000208 f
        // at 12.19 v running - 0.0002115 f
        // curve https://www.desmos.com/calculator/xiqfxmpjve
        @JvmField
        var SHOOTER_PID = PIDFCoefficients(0.0015, 0.65, 0.0, 0.00019)//0.0025, 0.05, 0.00005, 0.0025)
    }

    val pidController = PIDFController(
        PIDConstants.SHOOTER_PID.p,
        PIDConstants.SHOOTER_PID.i,
        PIDConstants.SHOOTER_PID.d,
        PIDConstants.SHOOTER_PID.f
    )
}

class RunShooterAlone(private val subsystem: Shooter) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.isRunning = true
    }

    override fun execute() {
        val xDist = subsystem.odometry.x
        val yDist = if (Robot.curTeam == Limelight.Team.BLUE) { 1.0 } else { -1.0 } * subsystem.odometry.y

        if (subsystem.manualEnabled) {
            subsystem.targetRPM = subsystem.manualTargetRpm
            subsystem.targetHood = subsystem.manualHoodTarget
        } else {
            val robotVels = subsystem.hardware.pinpointGetVel()
            var dist = sqrt(((-69/39.37) - xDist).pow(2.0) + ((-69/39.37) - yDist).pow(2.0))
            if (subsystem.robot.type == OpModeType.AUTO) {
                dist += 0.18
                if (subsystem.distanceFromGoal > 3.0) {
                    dist += 0.05
                }
            }
            subsystem.targetHood = (611.09248 * (0.0183648.pow(dist))).clamp(Constants.ShooterConstants.hoodFullUp, Constants.ShooterConstants.hoodFullDown)
            subsystem.targetRPM = ((210.0054*dist.pow(2)) + (-37.13228*dist) + 5253.45454).clamp(2500, 6000* Constants.ShooterConstants.gearRatio)
        }
    }

    override fun end(interrupted: Boolean) {
        subsystem.hardware.shooterMain = 0.0
        subsystem.isRunning = false
    }
}

class RunShooter(subsystem: Shooter): ParallelCommandGroup() {
    init {
        addCommands(
            RunShooterAlone(subsystem),
            LockTurntable(subsystem.robot.turntable)
        )
        addRequirements(subsystem, subsystem.robot.turntable)
    }
}