package org.firstinspires.ftc.teamcode.utils

import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.io.GamepadIO
import org.firstinspires.ftc.teamcode.io.TelemetryIO

class AutoSettingsTelemetry(settings: AutoSettings) {
    var rowsToCollect: Int = settings.rowsToCollect
        private set
    var lastIsPreloadForTeleop: Boolean = settings.lastIsPreloadForTeleop
        private set
    var isFarZone: Boolean = settings.isFarZone
        private set
    var endingSpot: Int = settings.endingSpot
        private set
    var shootingZonePreference: ShootingZonePreference = settings.shootingZonePreference
        private set
    var curTeam: Limelight.Team = settings.curTeam
        private set
    var extraArtifactCount: Int = settings.extraArtifactCount
        private set
    var extraArtifactSource: ExtraArtifactSource = settings.extraArtifactSource
        private set

    private val menu = TelemetryMenu(
        title = "Auto Settings",
        items = listOf(
            TelemetryMenuItem(
                label = "Rows to collect",
                value = { rowsToCollect.toString() },
                onDecrease = { rowsToCollect = (rowsToCollect - 1).coerceAtLeast(0) },
                onIncrease = { rowsToCollect = (rowsToCollect + 1).coerceAtMost(3) }
            ),
            TelemetryMenuItem(
                label = "Last is preload",
                value = { if (lastIsPreloadForTeleop) "Yes" else "No" },
                onSelect = { lastIsPreloadForTeleop = !lastIsPreloadForTeleop }
            ),
            TelemetryMenuItem(
                label = "Starting zone",
                value = { if (isFarZone) "Far" else "Goal" },
                onSelect = { isFarZone = !isFarZone }
            ),
            TelemetryMenuItem(
                label = "Ending spot",
                value = { if (endingSpot == 0) { "Side" } else if (endingSpot == 1) { "In Front" } else { "At Ending Spot" } },
                onDecrease = { endingSpot = (endingSpot - 1).coerceAtLeast(0) },
                onIncrease = { endingSpot = (endingSpot + 1).coerceAtMost(2) }
            ),
            TelemetryMenuItem(
                label = "Shooting zone",
                value = { shootingZonePreference.name },
                onDecrease = { shootingZonePreference = previousZone(shootingZonePreference) },
                onIncrease = { shootingZonePreference = nextZone(shootingZonePreference) }
            ),
            TelemetryMenuItem(
                label = "Team",
                value = { curTeam.name },
                onSelect = { curTeam = if (curTeam == Limelight.Team.BLUE) Limelight.Team.RED else Limelight.Team.BLUE }
            ),
            TelemetryMenuItem(
                label = "Extra artifacts",
                value = { extraArtifactCount.toString() },
                onDecrease = { extraArtifactCount = (extraArtifactCount - 1).coerceAtLeast(0) },
                onIncrease = { extraArtifactCount = (extraArtifactCount + 1).coerceAtMost(5) }
            ),
            TelemetryMenuItem(
                label = "Extra source",
                value = { extraArtifactSource.name },
                onSelect = { extraArtifactSource = nextExtraSource(extraArtifactSource) }
            )
        )
    )

    fun update(gamepad: GamepadIO) {
        menu.update(gamepad)
    }

    fun render(telemetry: TelemetryIO) {
        menu.render(telemetry)
    }

    fun buildSettings(): AutoSettings {
        return AutoSettings(
            rowsToCollect = rowsToCollect,
            lastIsPreloadForTeleop = lastIsPreloadForTeleop,
            isFarZone = isFarZone,
            endingSpot = endingSpot,
            shootingZonePreference = shootingZonePreference,
            curTeam = curTeam,
            extraArtifactCount = extraArtifactCount,
            extraArtifactSource = extraArtifactSource
        )
    }

    private fun nextZone(current: ShootingZonePreference): ShootingZonePreference {
        val values = ShootingZonePreference.values()
        val idx = (values.indexOf(current) + 1) % values.size
        return values[idx]
    }

    private fun previousZone(current: ShootingZonePreference): ShootingZonePreference {
        val values = ShootingZonePreference.values()
        val idx = (values.indexOf(current) - 1 + values.size) % values.size
        return values[idx]
    }

    private fun nextExtraSource(current: ExtraArtifactSource): ExtraArtifactSource {
        val values = ExtraArtifactSource.values()
        val idx = (values.indexOf(current) + 1) % values.size
        return values[idx]
    }
}
