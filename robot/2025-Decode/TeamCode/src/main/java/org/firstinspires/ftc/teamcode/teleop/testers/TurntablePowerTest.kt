package org.firstinspires.ftc.teamcode.teleop.testers

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.io.HardwareIO

@TeleOp(name = "TurntablePowerTest", group = "Tests")
class TurntablePowerTest : LinearOpMode() {

    override fun runOpMode() {
        val hardware = HardwareIO(hardwareMap, false)
        hardware.startIO()

        waitForStart()
        if (isStopRequested) return

        while (opModeIsActive()) {
            val power = (gamepad2.right_trigger - gamepad2.left_trigger).toDouble()

            hardware.turntable = power
            hardware.tick()

            telemetry.addData("--- Turntable Power Test ---", "")
            telemetry.addData("Power", "%.2f".format(power))
            telemetry.addData("Right Trigger", "%.2f".format(gamepad2.right_trigger))
            telemetry.addData("Left Trigger", "%.2f".format(gamepad2.left_trigger))
            telemetry.addData("Turntable Pos (ticks)", hardware.turntablePos())
            telemetry.update()
        }

        hardware.turntable = 0.0
        hardware.stopIO()
    }
}
