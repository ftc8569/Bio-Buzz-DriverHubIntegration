package org.firstinspires.ftc.test

import com.qualcomm.robotcore.hardware.Gamepad
import kotlinx.coroutines.delay
import org.firstinspires.ftc.teamcode.io.ButtonType
import org.firstinspires.ftc.teamcode.utils.AutoPaths
import org.firstinspires.ftc.teamcode.utils.AutoSettings
import org.firstinspires.ftc.teamcode.utils.AutoSettingsTelemetry
import org.firstinspires.ftc.teamcode.utils.PedroPathExporter
import org.firstinspires.ftc.test.SimCode.SimGamepad
import org.firstinspires.ftc.test.SimCode.SimTelemetry
import org.junit.Test
import org.junit.runner.RunWith
import org.junit.runners.JUnit4

@RunWith(JUnit4::class)
class AutoPathTelemetryTest {

    @Test
    fun exportAutoPath() {
        val simTelemetry = SimTelemetry(true)
        val settingsTelemetry = AutoSettingsTelemetry(AutoSettings())
        val gamepad = SimGamepad()

        // Simulate the settings loop like EBKAuto — loop until X is pressed
        while (!gamepad.getButton(ButtonType.X).isPressed) {
            gamepad.tick()
            settingsTelemetry.update(gamepad)
            settingsTelemetry.render(simTelemetry)
            Thread.sleep(50)
        }

        val settings = settingsTelemetry.buildSettings()
        val autoPaths = AutoPaths(settings)
        val ppJson = PedroPathExporter.export(autoPaths)

        val outputFile = java.io.File("auto_path_telemetry.pp")
        outputFile.writeText(ppJson)

        println("Saved: ${outputFile.absolutePath}")
        println("Segments: ${autoPaths.allSegments().size}")

        assert(autoPaths.allSegments().isNotEmpty()) { "Expected at least one segment" }
        assert(ppJson.contains("startPoint")) { "Expected valid .pp JSON" }
    }
}
