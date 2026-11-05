package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.controller.PIDController
import com.arcrobotics.ftclib.kotlin.extensions.util.clamp
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.GamepadIO
import org.firstinspires.ftc.teamcode.io.Input
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.utils.PIDCoefficients
import org.firstinspires.ftc.teamcode.utils.Tuple
import org.firstinspires.ftc.teamcode.utils.normalizeAngle
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.absoluteValue
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

class Drivetrain(val robot: Robot, val fieldCentric: Boolean = true) : SubsystemBase() {

    @Configurable
    object DriveConstants {
        var operatorSpeedReduction: Double = 0.4

        // Encoder ticks to inches conversion factor
        var TICKS_PER_METER = 19571.0 // TODO: get actual value
        var MAX_TICKS_PER_MIN = 537.7*312.0;
        var DRIVETRAIN_METER_RADIUS = 0.05;

        var ANGLING_PID = PIDCoefficients(2.7, 0.0, 0.1);
    }

    var autoAim: Boolean = false

    var relativeDrivingHeading: Double = PI // robot.hardware.pinpointGetPose().getHeading(AngleUnit.RADIANS)

    val hardware = robot.hardware

    var isCompMode = Robot.isComingFromAuto

    init {
        autoSetAutoCentric()
        robot.telemetry.addData("RelativeDrivingHeading", relativeDrivingHeading, TelemetryGroups.DRIVETRAIN)
    }

    fun autoSetAutoCentric() {
        relativeDrivingHeading = if (isCompMode) {
            if (Robot.curTeam == Limelight.Team.BLUE) { PI*1.5 } else { PI*0.5 }
        } else {
            PI
        }
    }

    var anglePID: PIDController = PIDController(
        DriveConstants.ANGLING_PID.p,
        DriveConstants.ANGLING_PID.i,
        DriveConstants.ANGLING_PID.d
    );

    // Goal position in inches for auto-aim, derived from Constants.FieldConstants
    var targetPos: Tuple<Double, Double> = Tuple(
        Constants.FieldConstants.goalX * 39.37,
        Constants.FieldConstants.goalY * 39.37
    )

    override fun periodic() {
        val start = System.nanoTime()

        val end = System.nanoTime()
        robot.telemetry.addData("Drivetrain Exec ms", (end - start) / 1e6, TelemetryGroups.DRIVETRAIN)
    }

    fun resetFieldCentric() {
        relativeDrivingHeading = robot.hardware.pinpointGetPose().getHeading(AngleUnit.RADIANS)
    }
}

class Drive(
    private val subsystem: Drivetrain,
    private val gamepad1: GamepadIO,
    private val gamepad2: GamepadIO,
    private var baseSpeedConstant: Double = 1.0
) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
    }

    fun getDriveCommands(): Array<Double> {
        val driverY = -gamepad1.getInputValue(Input.LeftStickY) // Remember, Y stick value is reversed
        val driverX = gamepad1.getInputValue(Input.LeftStickX)
        val driverRx = gamepad1.getInputValue(Input.RightStickX)

        val operatorY =
            (if (abs(gamepad2.getInputValue(Input.LeftStickY)) > 0.1) -gamepad2.getInputValue(Input.LeftStickY) else 0f).toDouble()
        val operatorX =
            if (abs(gamepad2.getInputValue(Input.LeftStickX)) > 0.1) gamepad2.getInputValue(Input.LeftStickX) * 1.1 else 0.0
        val operatorRx =
            (if (abs(gamepad2.getInputValue(Input.RightStickX)) > 0.1) gamepad2.getInputValue(Input.RightStickX) else 0f).toDouble()

        val y = (driverY + (operatorY * Drivetrain.DriveConstants.operatorSpeedReduction)).coerceIn(-1.0, 1.0)
        val x = (driverX + (operatorX * Drivetrain.DriveConstants.operatorSpeedReduction)).coerceIn(-1.0, 1.0)
        val rx = (driverRx + (operatorRx * Drivetrain.DriveConstants.operatorSpeedReduction)).coerceIn(-1.0, 1.0)

        var speedConstant = baseSpeedConstant
        if (gamepad1.getInputValue(Input.RightTrigger) > 0.2) speedConstant = 0.5

        return arrayOf(x, y, rx, speedConstant)
    }

    override fun execute() {
        val driveCommands = getDriveCommands()
        val x = driveCommands[0]
        val y = driveCommands[1]
        val rx = driveCommands[2]
        val speedConstant = driveCommands[3]

        var rotX = x

        if (rotX.absoluteValue < 0.05) {
            rotX = 0.0
        }

        var rotY = y
        if(subsystem.fieldCentric) {
            val direction = subsystem.hardware.pinpointGetPose().getHeading(AngleUnit.RADIANS) - subsystem.relativeDrivingHeading

            rotX = (cos(-direction) * x) - (sin(-direction) * y)
            rotY = (sin(-direction) * x) + (cos(-direction) * y)
        }

        rotX *= 1.1

        val denominator = max(abs(rotY) + abs(rotX) + abs(rx), 1.0)
        var frontLeftPower = (rotY + rotX + rx) / denominator
        var backLeftPower = (rotY - rotX + rx) / denominator
        var frontRightPower = (rotY - rotX - rx) / denominator
        var backRightPower = (rotY + rotX - rx) / denominator

        subsystem.robot.telemetry.addData("AutoAim", subsystem.autoAim, TelemetryGroups.DRIVETRAIN)
        if (subsystem.autoAim) {
            val targetAngle = normalizeAngle(atan2((-subsystem.targetPos.y - (subsystem.robot.odometry.y*39.37
                    )), -((if (Robot.curTeam == Limelight.Team.RED) subsystem.targetPos.x else -subsystem.targetPos.x) - (subsystem.robot.odometry.x*39.37
            ))) - 0.5*Math.PI);
            val rotationMultiplier = subsystem.anglePID.calculate(normalizeAngle(subsystem.robot.odometry.heading - targetAngle), 0.0);
            frontLeftPower = (frontLeftPower - rotationMultiplier).clamp(-0.7, 0.7);
            frontRightPower = (frontRightPower + rotationMultiplier).clamp(-0.7, 0.7);
            backLeftPower = (backLeftPower - rotationMultiplier).clamp(-0.7, 0.7);
            backRightPower = (backRightPower + rotationMultiplier).clamp(-0.7, 0.7);
        }

        subsystem.robot.hardware.frontLeft = frontLeftPower * speedConstant
        subsystem.robot.hardware.backLeft = backLeftPower * speedConstant
        subsystem.robot.hardware.frontRight = frontRightPower * speedConstant
        subsystem.robot.hardware.backRight = backRightPower * speedConstant
    }

    override fun end(interrupted: Boolean) {
        subsystem.robot.hardware.frontLeft = 0.0
        subsystem.robot.hardware.backLeft = 0.0
        subsystem.robot.hardware.frontRight = 0.0
        subsystem.robot.hardware.backRight = 0.0
    }
}


