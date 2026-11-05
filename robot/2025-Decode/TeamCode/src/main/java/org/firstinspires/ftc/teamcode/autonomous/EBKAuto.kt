package org.firstinspires.ftc.teamcode.autonomous

import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.io.HardwareGamepad
import org.firstinspires.ftc.teamcode.io.HardwareIO
import org.firstinspires.ftc.teamcode.io.JoinedTelemetryIO
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing
import org.firstinspires.ftc.teamcode.utils.AutoSettings
import org.firstinspires.ftc.teamcode.utils.AutoSettingsTelemetry
import org.firstinspires.ftc.teamcode.utils.ExtraArtifactSource
import org.firstinspires.ftc.teamcode.utils.ShootingZonePreference
import org.firstinspires.ftc.teamcode.utils.buildAutoCommand

@Autonomous(name = "EBKAuto", group = "Competition")
class EBKAuto: LinearOpMode() {

    companion object AutoSettings {
        var rowsToCollect = 3
        var lastIsPreloadForTeleop = true
        var isFarZone = true
        var endingSpot = 0
        var shootingZonePreference = ShootingZonePreference.Closest
        var curTeam = Limelight.Team.BLUE
        var extraArtifactCount = 0
        var extraArtifactSource = ExtraArtifactSource.RampDescore
    }

    override fun runOpMode() {
        val joinedTelemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)
        val telemetryIo = JoinedTelemetryIO(joinedTelemetry)

        val driverGamepad = HardwareGamepad(gamepad1)
        val operatorGamepad = HardwareGamepad(gamepad2)

        val robot = Robot(
            HardwareIO(hardwareMap, true), driverGamepad, operatorGamepad,
            telemetryIo, OpModeType.AUTO, hardwareMap
        )
        Robot.curTeam = Limelight.Team.BLUE

        val pathing = Pathing(hardwareMap, robot)

        val settingsTelemetry = AutoSettingsTelemetry(
            AutoSettings(
                rowsToCollect = rowsToCollect,
                lastIsPreloadForTeleop = lastIsPreloadForTeleop,
                isFarZone = isFarZone,
                endingSpot = endingSpot,
                shootingZonePreference = shootingZonePreference,
                curTeam = curTeam,
                extraArtifactCount = extraArtifactCount,
                extraArtifactSource = extraArtifactSource
            )
        )

        while (opModeInInit()) {
            operatorGamepad.tick()
            settingsTelemetry.update(operatorGamepad)
            settingsTelemetry.render(telemetryIo)
            telemetryIo.update()
        }

        waitForStart()
        if (isStopRequested) {
            robot.stop()
            return
        }

        val settings = settingsTelemetry.buildSettings()
        Robot.curTeam = settings.curTeam

        buildAutoCommand(robot, pathing, settings, telemetryIo).schedule()

        while (opModeIsActive()) {
            robot.run()
            joinedTelemetry.addData("Detected Motif", robot.hardware.limelightDetectedMotif())
        }

        robot.stop()
    }
}
