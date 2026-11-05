package org.firstinspires.ftc.teamcode.teleop.testers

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

@TeleOp(name = "TurntableTest", group = "Tests")
class TurntableTest : LinearOpMode() {

    override fun runOpMode() {
        val telemetryThread = HardwareThreadedTelemetry(telemetry)
        telemetryThread.start()

        Robot.isComingFromAuto = false

        val robot = Robot(
            HardwareIO(hardwareMap, false),
            HardwareGamepad(gamepad1),
            HardwareGamepad(gamepad2),
            telemetryThread,
            OpModeType.TELEOP
        )

        // Configure these values to set the initial position on the field
        val xPos = 0.0
        val yPos = 0.0
        val heading = Math.PI

        robot.hardware.setPinpointPos(
            Pose2D(DistanceUnit.METER, xPos, yPos, AngleUnit.RADIANS, heading)
        )

        robot.odometry.x = xPos
        robot.odometry.y = yPos
        robot.odometry.heading = heading

        // Set LockTurntable as the default command so it runs continuously
        robot.turntable.defaultCommand = LockTurntable(robot.turntable)

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        while (opModeIsActive()) {
            robot.run()

            PanelsField.field.update()

            telemetryThread.addData("Current Team", Robot.curTeam)
            telemetryThread.addData("Odometry X (m)", robot.odometry.x)
            telemetryThread.addData("Odometry Y (m)", robot.odometry.y)
            telemetryThread.addData("Heading (deg)", Math.toDegrees(robot.odometry.heading))
        }

        robot.stop()
    }
}
