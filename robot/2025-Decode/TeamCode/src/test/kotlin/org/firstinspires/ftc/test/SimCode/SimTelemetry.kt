package org.firstinspires.ftc.test.SimCode

import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.io.TelemetryIO

class SimTelemetry(private val printTelemetry: Boolean = false): TelemetryIO {
    override fun addData(key: String, value: Any?, vararg groups: TelemetryGroups?) {
        if (printTelemetry) {
            println("$key: $value")
        }
    }

    override fun setActiveGroups(groups: Array<TelemetryGroups>) {
       return
    }

    override fun stopTelemetry() {}
}