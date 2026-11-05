package org.firstinspires.ftc.test

import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.utils.AutoPaths
import org.firstinspires.ftc.teamcode.utils.AutoSettings
import org.firstinspires.ftc.teamcode.utils.ExtraArtifactSource
import org.firstinspires.ftc.teamcode.utils.PedroPathExporter
import org.firstinspires.ftc.teamcode.utils.ShootingZonePreference
import org.junit.Test
import org.junit.runner.RunWith
import org.junit.runners.JUnit4
import java.io.File

/**
 * Pass settings via system properties when running the test:
 *
 *   ./gradlew :TeamCode:testDebugUnitTest \
 *       --tests "*AutoPathExportTest.exportAutoPathCustom" \
 *       -Dauto.team=RED \
 *       -Dauto.start=far \
 *       -Dauto.rows=2 \
 *       -Dauto.lastPreload=false \
 *       -Dauto.zone=goal \
 *       -Dauto.ending=1 \
 *       -Dauto.extraArtifacts=2
 *       -Dauto.extraSource=hp
 *
 * All properties are optional and default to the same values as AutoSettings().
 */
@RunWith(JUnit4::class)
class AutoPathExportTest {

    @Test
    fun exportAutoPathCustom() {
        val teamStr = (System.getProperty("auto.team") ?: "BLUE").uppercase()
        val team = if (teamStr == "RED") Limelight.Team.RED else Limelight.Team.BLUE

        val start = if ((System.getProperty("auto.start") ?: "far") == "goal") false else true

        val rows = (System.getProperty("auto.rows") ?: "3").toIntOrNull() ?: 3

        val lastIsPreload = (System.getProperty("auto.lastPreload") ?: "true").lowercase() != "false"

        val zoneStr = (System.getProperty("auto.zone") ?: "closest").lowercase()
        val zone = when (zoneStr) {
            "far" -> ShootingZonePreference.FarZone
            "goal" -> ShootingZonePreference.GoalZone
            else -> ShootingZonePreference.Closest
        }

        val ending = (System.getProperty("auto.ending") ?: "0").toIntOrNull() ?: 0

        val extraArtifacts = (System.getProperty("auto.extraArtifacts") ?: "0").toIntOrNull() ?: 0

        val extraSourceStr = (System.getProperty("auto.extraSource") ?: "ramp").lowercase()
        val extraSource = when (extraSourceStr) {
            "hp" -> ExtraArtifactSource.HumanPlayer
            else -> ExtraArtifactSource.RampDescore
        }

        val settings = AutoSettings(
            rowsToCollect = rows,
            lastIsPreloadForTeleop = lastIsPreload,
            isFarZone = start,
            endingSpot = ending,
            shootingZonePreference = zone,
            curTeam = team,
            extraArtifactCount = extraArtifacts,
            extraArtifactSource = extraSource
        )

        println("Settings: $settings")

        val autoPaths = AutoPaths(settings)
        val ppJson = PedroPathExporter.export(autoPaths)

        val outputFile = File("auto_path_export.pp")
        outputFile.writeText(ppJson)

        println("Exported ${autoPaths.allSegments().size} path segments")
        println("Saved to: ${outputFile.absolutePath}")
        println("Load this file at https://visualizer.pedropathing.com/")
    }

    @Test
    fun exportDefaultSettings() {
        val settings = AutoSettings()
        val autoPaths = AutoPaths(settings)
        val ppJson = PedroPathExporter.export(autoPaths)

        val outputFile = File("auto_path_default.pp")
        outputFile.writeText(ppJson)

        println("Exported default auto path to: ${outputFile.absolutePath}")
        println("Segments: ${autoPaths.allSegments().size}")

        assert(autoPaths.allSegments().isNotEmpty())
        assert(ppJson.contains("startPoint"))
        assert(ppJson.contains("lines"))
    }
}
