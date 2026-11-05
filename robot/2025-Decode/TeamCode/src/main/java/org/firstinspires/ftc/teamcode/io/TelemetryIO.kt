package org.firstinspires.ftc.teamcode.io

interface TelemetryIO {
    fun addData(key: String, value: Any?, vararg groups: TelemetryGroups?)

    fun setActiveGroups(groups: Array<TelemetryGroups>)

    fun update() {

    }

    fun stopTelemetry()
}

enum class TelemetryGroups {
    ODOMETRY,
    SHOOTER,
    TURNTABLE,
    INTAKE,
    SPICERACK,
    TRANSFER,
    DRIVETRAIN,
    LIMELIGHT
}