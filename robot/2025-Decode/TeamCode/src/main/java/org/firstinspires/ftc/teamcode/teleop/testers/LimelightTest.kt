package org.firstinspires.ftc.teamcode.teleop.testers

import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

@TeleOp(name = "LimelightTest", group = "Tests")
class LimelightTest: LinearOpMode() {

    override fun runOpMode() {
        val limelight = hardwareMap.get(Limelight3A::class.java, "limelight")

        telemetry.msTransmissionInterval = 11

        limelight.pipelineSwitch(0)
        limelight.start()

        waitForStart()
        if (isStopRequested) return

        while(opModeIsActive()) {
            val result = limelight.latestResult
            if(result != null && result.isValid) {
                telemetry.addData("tx", result.tx)
                telemetry.addData("ty", result.ty)
                telemetry.addData("Botpose", result.botpose.toString())
            }
        }
    }
}