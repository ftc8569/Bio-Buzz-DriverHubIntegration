package org.firstinspires.ftc.teamcode.teleop.testers

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry

@TeleOp(name = "ColorTester", group = "Tests")
class ColorTester: LinearOpMode() {


    override fun runOpMode() {
        val telemetryThread = HardwareThreadedTelemetry(telemetry)
        telemetryThread.start()

        var hardware = HardwareIO(hardwareMap, false)

        waitForStart()
        if (isStopRequested) return

        while (opModeIsActive()) {
            hardware.tick()

            var detectedColors = hardware.colorSensorRGBA()
            var Red = detectedColors.red * 255
            var Green = detectedColors.green * 255
            var Blue = detectedColors.blue * 255
            var Alpha = detectedColors.alpha * 255

            var Green1 = 10
            var Purple = 5
            var Empty1 = 0


            telemetry.addData("Red", Red)
            telemetry.addData("Green", Green)
            telemetry.addData("Blue", Blue)
            telemetry.addData("Alpha", Alpha)

            if (Red + Green + Blue > 0.01 || Alpha > 0.8){
                if ((Green > Blue && Green > Red)&& Alpha>15) {
                    telemetry.addData("Color", Green1)
                } else if (((Blue + Red) > Green)&& Alpha>15) {
                    telemetry.addData("Color", Purple)
                } else {
                    telemetry.addData("Color", Empty1)
                }
            } else {
                telemetry.addData("Color", Empty1)
            }


        }
        hardware.stopIO()
        telemetryThread.stopThread()
    }
}