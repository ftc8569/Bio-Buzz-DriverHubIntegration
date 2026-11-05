package org.firstinspires.ftc.teamcode.io

import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import org.firstinspires.ftc.robotcore.external.Telemetry
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.CopyOnWriteArrayList

class HardwareThreadedTelemetry(robotTelemetry: Telemetry) : TelemetryIO, Thread() {
    private data class Entry(val data: Any, val groups: Array<out TelemetryGroups?>)
    private val data = ConcurrentHashMap<String, Entry>(64)
    private val activeGroups = CopyOnWriteArrayList<TelemetryGroups>()

    private val joinedTelemetry: JoinedTelemetry =
        JoinedTelemetry(PanelsTelemetry.ftcTelemetry, robotTelemetry)

    @Volatile
    private var running = true

    override fun addData(key: String, value: Any?, vararg groups: TelemetryGroups?) {
        if (value == null) data[key] = Entry("null", groups)
        else data[key] = Entry(value, groups)
    }

    override fun setActiveGroups(groups: Array<TelemetryGroups>) {
        activeGroups.clear()
        activeGroups.addAll(groups)
    }

    override fun run() {
        while (running && !isInterrupted) {
            try {
                for ((key, value) in data) {
                    if(value.groups.isEmpty() || activeGroups.any { it in value.groups })
                        joinedTelemetry.addData(key, value.data)
                }
                joinedTelemetry.update()
                sleep(50)
            } catch (e: InterruptedException) {
                println(e)
                break
            }
        }
    }

    fun stopThread() {
        running = false
        interrupt()
        join()
    }

    override fun stopTelemetry() {
        stopThread()
    }
}