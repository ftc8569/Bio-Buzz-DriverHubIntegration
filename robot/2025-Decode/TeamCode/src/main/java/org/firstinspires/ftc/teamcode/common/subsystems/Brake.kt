package org.firstinspires.ftc.teamcode.common.subsystems
import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.Input
import kotlin.math.abs


class Brake(private val robot: Robot) : SubsystemBase() {

    @Configurable
    object BrakeConstants {
        // Servo positions
        var BRAKE_CLOSED = 0.64
        var BRAKE_OPEN = 0.80  // ~30 degrees since ftc SERVO class is out of 1
        var BRAKE_PARK = BRAKE_OPEN+0.2

        var BACK_BRAKE_OFFSET = -0.25
    }

    init {
        releaseBrake()
    }

    fun engageBrake() {
        robot.hardware.brakeBack = BrakeConstants.BRAKE_OPEN + BrakeConstants.BACK_BRAKE_OFFSET
        robot.hardware.brakeFront = BrakeConstants.BRAKE_OPEN
    }

    fun engagePark() {
        robot.hardware.brakeFront = BrakeConstants.BRAKE_PARK
        robot.hardware.brakeBack = BrakeConstants.BRAKE_CLOSED + BrakeConstants.BACK_BRAKE_OFFSET
    }

    fun releaseBrake() {
        robot.hardware.brakeBack = BrakeConstants.BRAKE_CLOSED + BrakeConstants.BACK_BRAKE_OFFSET
        robot.hardware.brakeFront = BrakeConstants.BRAKE_CLOSED
    }
}

class EngageBrake(private val brake: Brake) : CommandBase() {

    init {
        addRequirements(brake)
    }

    override fun initialize() {
        brake.engageBrake()
    }

    override fun isFinished(): Boolean = true
}

class EngagePark(private val brake: Brake) : CommandBase() {
    init {
        addRequirements(brake)
    }

    override fun initialize() {
        brake.engagePark()
    }

    override fun isFinished(): Boolean = true
}

class ReleaseBrake(private val brake: Brake) : CommandBase() {

    init {
        addRequirements(brake)
    }

    override fun initialize() {
        brake.releaseBrake()
    }

    override fun isFinished(): Boolean = true
}

class ToggleBrake(private val brake: Brake) : CommandBase() {

    companion object {
        private var engaged = false
    }

    init {
        addRequirements(brake)
    }

    override fun initialize() {
        if (engaged) {
            brake.releaseBrake()
        } else {
            brake.engageBrake()
        }
        engaged = !engaged
    }

    override fun isFinished(): Boolean = true
}

class AutoBrake(private val brake : Brake, private val robot: Robot) : CommandBase() {
    init {
        addRequirements(brake)
    }

    override fun execute(){
        val driverY = abs(robot.gamepad1.getInputValue(Input.LeftStickY))
        val driverX = abs(robot.gamepad1.getInputValue(Input.LeftStickX))
        val driverRx = abs(robot.gamepad1.getInputValue(Input.RightStickX))

        // Operator inputs (match their 0.1 deadzone)
        val opY = abs(robot.gamepad2.getInputValue(Input.LeftStickY))
        val opX = abs(robot.gamepad2.getInputValue(Input.LeftStickX))
        val opRx = abs(robot.gamepad2.getInputValue(Input.RightStickX))

        val driverIdle = driverY < 0.05 && driverX < 0.05 && driverRx < 0.05
        val operatorIdle = opY < 0.1 && opX < 0.1 && opRx < 0.1

        if (driverIdle && operatorIdle && robot.shooter.isRunning) {
            brake.engageBrake()
        } else {
            brake.releaseBrake()

        }
    }
}