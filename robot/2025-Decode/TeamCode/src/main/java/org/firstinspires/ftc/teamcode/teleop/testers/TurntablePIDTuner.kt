package org.firstinspires.ftc.teamcode.teleop.testers

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.field.PanelsField
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.LockTurntable
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.utils.Tuple
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

@TeleOp(name = "TurntablePIDTuner", group = "Tests")
class TurntablePIDTuner : LinearOpMode() {

    @Configurable
    object TunerConstants {
        var DWELL_MS = 1500L
        var STEP_DWELL_MS = 50L
        var STEP_SIZE_DEG = 1.0
        var TARGET_DISTANCE_INCHES = 100.0
    }

    private enum class Phase {
        MOVE_NEG45,
        MOVE_POS45,
        STEP_BACK,
        MOVE_CENTER
    }

    private fun angleToTargetPos(angleRad: Double): Tuple<Double, Double> {
        // Robot is at (0,0) with heading PI
        // LockTurntable computes: fieldAngle = atan2(targetY - robotY, targetX - robotX)
        //                         roughTargetAngle = fieldAngle - heading
        // So fieldAngle = angleRad + PI
        val fieldAngle = angleRad + Math.PI
        val d = TunerConstants.TARGET_DISTANCE_INCHES
        return Tuple(cos(fieldAngle) * d, sin(fieldAngle) * d)
    }

    override fun runOpMode() {
        val telemetryThread = HardwareThreadedTelemetry(telemetry)
        telemetryThread.start()

        telemetryThread.setActiveGroups(arrayOf(TelemetryGroups.TURNTABLE))

        Robot.isComingFromAuto = false

        val robot = Robot(
            HardwareIO(hardwareMap, false),
            HardwareGamepad(gamepad1),
            HardwareGamepad(gamepad2),
            telemetryThread,
            OpModeType.TELEOP
        )

        robot.hardware.setPinpointPos(
            Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, Math.PI)
        )
        robot.odometry.x = 0.0
        robot.odometry.y = 0.0
        robot.odometry.heading = Math.PI

        robot.turntable.customTargetPos = true
        robot.turntable.targetPos = angleToTargetPos(Math.toRadians(-45.0))
        robot.turntable.defaultCommand = LockTurntable(robot.turntable)

        var phase = Phase.MOVE_NEG45
        var targetRad = Math.toRadians(-45.0)
        var phaseStartTime = System.currentTimeMillis()
        var stepTargetDeg = 45.0

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        while (opModeIsActive()) {
            val positionRad = robot.turntable.rawRotation
            val errorRad = targetRad - positionRad
            val elapsed = System.currentTimeMillis() - phaseStartTime

            PanelsField.field.moveCursor(0.0, 0.0)
            PanelsField.field.setStyle("orange", "orange", 1.0)
            PanelsField.field.line(-20 * cos(targetRad), -20 * sin(targetRad))

            when (phase) {
                Phase.MOVE_NEG45 -> {
                    targetRad = Math.toRadians(-45.0)
                    if (elapsed > TunerConstants.DWELL_MS && abs(errorRad) < Math.toRadians(2.0)) {
                        phase = Phase.MOVE_POS45
                        phaseStartTime = System.currentTimeMillis()
                    }
                }
                Phase.MOVE_POS45 -> {
                    targetRad = Math.toRadians(45.0)
                    if (elapsed > TunerConstants.DWELL_MS && abs(errorRad) < Math.toRadians(2.0)) {
                        phase = Phase.STEP_BACK
                        stepTargetDeg = 45.0
                        phaseStartTime = System.currentTimeMillis()
                    }
                }
                Phase.STEP_BACK -> {
                    targetRad = Math.toRadians(stepTargetDeg)
                    if (elapsed > TunerConstants.STEP_DWELL_MS) {
                        stepTargetDeg -= TunerConstants.STEP_SIZE_DEG
                        phaseStartTime = System.currentTimeMillis()
                        if (stepTargetDeg < -45.0) {
                            phase = Phase.MOVE_CENTER
                        }
                    }
                }
                Phase.MOVE_CENTER -> {
                    targetRad = 0.0
                    if (elapsed > TunerConstants.DWELL_MS && abs(errorRad) < Math.toRadians(2.0)) {
                        phase = Phase.MOVE_NEG45
                        phaseStartTime = System.currentTimeMillis()
                    }
                }
            }

            robot.turntable.targetPos = angleToTargetPos(targetRad)

            telemetryThread.addData("Target (deg)", String.format("%.2f", Math.toDegrees(targetRad)))
            telemetryThread.addData("Position (deg)", String.format("%.2f", Math.toDegrees(positionRad)))
            telemetryThread.addData("Error (deg)", String.format("%.2f", Math.toDegrees(errorRad)))
            telemetryThread.addData("Phase", phase.name)

            robot.run()
        }

        robot.stop()
    }
}
