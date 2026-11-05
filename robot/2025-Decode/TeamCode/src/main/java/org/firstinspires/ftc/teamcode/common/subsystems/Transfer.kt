package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.RobotIO
import org.firstinspires.ftc.teamcode.io.TelemetryGroups

class Transfer(val robot: Robot) : SubsystemBase() {
    val hardware: RobotIO = robot.hardware
    override fun periodic() {
        val start = System.nanoTime()

        val end = System.nanoTime()
        robot.telemetry.addData("Transfer Exec ms", (end - start) / 1e6, TelemetryGroups.TRANSFER)
    }

    fun turnOn() {
        hardware.transfer = 0.75
    }

    fun unjam() {
        hardware.transfer = -0.75
    }

    fun turnOff() {
        hardware.transfer = 0.0
    }
}

class RunTransfer(private val subsystem: Transfer) : CommandBase() {

    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.turnOn()
    }

    override fun execute() {
        val currentSlot = subsystem.robot.spiceRack.currentRot.toInt();
        if (currentSlot%2==1) {
            if (currentSlot==1) {
                SpiceRack.slotColors[1] == BallColor.Empty;
            } else if (currentSlot==3) {
                SpiceRack.slotColors[0] == BallColor.Empty;
            } else if (currentSlot==5) {
                SpiceRack.slotColors[2] == BallColor.Empty;
            }
        }
    }

    override fun end(interrupted: Boolean) {
        subsystem.turnOff()
    }

    override fun isFinished(): Boolean {
        return false
    }

}

class UnjamTransfer(private val subsystem: Transfer) : CommandBase() {
    private var startTime: Long = 0L

    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.unjam()
        startTime = System.currentTimeMillis()
    }

    override fun end(interrupted: Boolean) {
        subsystem.turnOff()
    }

    override fun isFinished(): Boolean {
        return System.currentTimeMillis()-startTime > 250
    }
}