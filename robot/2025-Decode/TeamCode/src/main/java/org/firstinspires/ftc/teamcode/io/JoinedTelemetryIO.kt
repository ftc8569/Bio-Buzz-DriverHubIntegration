package org.firstinspires.ftc.teamcode.io

import com.bylazar.telemetry.JoinedTelemetry
import java.util.concurrent.CopyOnWriteArrayList

class JoinedTelemetryIO(private var joinedTelemetry: JoinedTelemetry): TelemetryIO {
    private val activeGroups = CopyOnWriteArrayList<TelemetryGroups>()

    override fun addData(key: String, value: Any?, vararg groups: TelemetryGroups?) {
        if(groups.isEmpty() || activeGroups.any { it in groups })
            joinedTelemetry.addData(key, value)
    }

    override fun setActiveGroups(groups: Array<TelemetryGroups>) {
        activeGroups.clear()
        activeGroups.addAll(groups)
    }

    override fun update() {
        joinedTelemetry.update()
    }

    override fun stopTelemetry() {
    }
}