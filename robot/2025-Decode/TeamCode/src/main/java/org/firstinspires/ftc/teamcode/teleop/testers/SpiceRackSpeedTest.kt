package org.firstinspires.ftc.teamcode.teleop.testers

import com.arcrobotics.ftclib.command.CommandScheduler
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.SpiceRack
import org.firstinspires.ftc.teamcode.common.subsystems.SpinFullRotation
import org.firstinspires.ftc.teamcode.io.DummyGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry

@TeleOp(name = "SpiceRackSpeedTest", group = "Tests")
class SpiceRackSpeedTest : LinearOpMode() {

    override fun runOpMode() {
        val telemetryThread = HardwareThreadedTelemetry(telemetry)
        telemetryThread.start()

        Robot.isComingFromAuto = false

        val robot = Robot(
            HardwareIO(hardwareMap, false),
            DummyGamepad(),
            DummyGamepad(),
            telemetryThread,
            OpModeType.TELEOP
        )

        var lastRotationTimeMs = 0.0
        var spinCommand: SpinFullRotation? = null
        var isSpinning = false
        var lastA = false
        var runCount = 0

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        while (opModeIsActive()) {
            robot.run()

            val aPressed = gamepad1.a && !lastA
            lastA = gamepad1.a

            if (aPressed && !isSpinning) {
                spinCommand = SpinFullRotation(robot.spiceRack)
                spinCommand!!.schedule()
                isSpinning = true
            }

            if (isSpinning && spinCommand != null && !CommandScheduler.getInstance().isScheduled(spinCommand)) {
                lastRotationTimeMs = spinCommand!!.elapsedMs
                isSpinning = false
                runCount++
            }

            telemetryThread.addData("--- SpiceRack Speed Test ---", "")
            telemetryThread.addData("Press A to spin full rotation", "")
            telemetryThread.addData("Spinning", isSpinning)
            telemetryThread.addData("Run #", runCount)
            telemetryThread.addData("Last Full Rotation (ms)", "%.1f".format(lastRotationTimeMs))
            telemetryThread.addData("Current Rot", "%.3f".format(robot.spiceRack.currentRot))
            telemetryThread.addData("Target Rot", robot.spiceRack.targetRot)
            telemetryThread.addData("Slot Colors", SpiceRack.slotColors.joinToString { it.name })
        }

        robot.stop()
    }
}
