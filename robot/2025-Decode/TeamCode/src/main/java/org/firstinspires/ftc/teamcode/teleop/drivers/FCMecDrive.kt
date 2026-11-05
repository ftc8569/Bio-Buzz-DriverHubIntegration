package org.firstinspires.ftc.teamcode.teleop.drivers

import com.bylazar.field.PanelsField
import com.bylazar.field.Style
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.HardwareThreadedTelemetry
import org.firstinspires.ftc.teamcode.io.TelemetryGroups

@TeleOp(name = "FieldCentricMecanumDrive", group = "Competition")
class FCMecDrive: LinearOpMode() {

    override fun runOpMode() {
        val telemetryThread = HardwareThreadedTelemetry(telemetry)
        telemetryThread.start()

        // You can enable and disable different groups of telemetry here!
        // telemetryThread.setActiveGroups(arrayOf(TelemetryGroups.SPICERACK))
         telemetryThread.setActiveGroups(arrayOf(TelemetryGroups.SHOOTER, TelemetryGroups.TURNTABLE,
             TelemetryGroups.SPICERACK, TelemetryGroups.DRIVETRAIN, TelemetryGroups.ODOMETRY,
             TelemetryGroups.INTAKE, TelemetryGroups.LIMELIGHT, TelemetryGroups.TURNTABLE))

        val robot = Robot(
            HardwareIO(hardwareMap, false),
            HardwareGamepad(gamepad1),
            HardwareGamepad(gamepad2),
            telemetryThread,
            OpModeType.TELEOP
        )

        while (opModeInInit()) {
            telemetryThread.addData("Coming From Auto", Robot.isComingFromAuto)
        }

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        var tickTime = System.nanoTime()
        var tickDuration = 0L
        while(opModeIsActive()) {
            PanelsField.field.setStyle(
                Style(
                    fill = "red",
                    outlineFill = "blue",
                    outlineWidth = 2.0
                )
            )

            robot.run()

            /*
            Start keeping an eye on performance, I also added PanelsTelemetry so we can see it in the panel
            over time and watch for dips in performance. We want to aim for roughly 100 Hz loop frequency.
             */

            PanelsField.field.update()

            tickDuration = System.nanoTime() - tickTime
            tickTime = System.nanoTime()

            telemetryThread.addData("Current Team", Robot.curTeam)
            telemetryThread.addData("Loop Frequency", "%.2f Hz".format(1.0e9 / tickDuration))
            telemetryThread.addData("Tick Duration", "%d ms".format(tickDuration))
        }

        Robot.isComingFromAuto = false
        robot.stop()
    }

}