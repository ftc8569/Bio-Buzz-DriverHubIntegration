package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.controller.PIDController
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.RobotIO
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.utils.PIDCoefficients

class Intake(val robot: Robot) : SubsystemBase() {

    private val hardware: RobotIO = robot.hardware

    var isIntake = true;
    var isRunning = false;
    var sinceWasRunningIntake = System.currentTimeMillis()
    var intakePower: Double = 1.0

    override fun periodic() {
        val start = System.nanoTime()

        val currentRPM = hardware.intakeRPM()

        pidController.p = PIDConstants.INTAKE_PID.p
        pidController.i = PIDConstants.INTAKE_PID.i
        pidController.d = PIDConstants.INTAKE_PID.d

        val output = pidController.calculate(currentRPM, if (isRunning) {
            Constants.IntakeConstants.targetRPM.toDouble() * if (isIntake) { 1.0 } else { -1.0 }
        } else {
            0.0
        })
        hardware.intake = if (isRunning) intakePower else 0.0
        if (robot.shooter.isRunning && !robot.shooter.idleMode) {
            hardware.intake = 0.0
        } else if (!isRunning && System.currentTimeMillis()-sinceWasRunningIntake < 450 && System.currentTimeMillis()-sinceWasRunningIntake > 300) {
            hardware.intake = -intakePower
        }

        robot.telemetry.addData("Intake Exec ms", (System.nanoTime() - start) / 1e6, TelemetryGroups.INTAKE)
    }
}

class RunIntake(private val subsystem: Intake, private val power: Double = 1.0) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.intakePower = power;
        subsystem.isIntake = true;
        subsystem.isRunning = true;
    }

    override fun execute() {
        // don't run intake while spice rack is indexing to prevent it clogging spice rack
//        subsystem.isRunning = !(subsystem.robot.spiceRack.angleError() > PI*1.0 && subsystem.robot.spiceRack.speed < 3.0);
    }

    override fun end(interrupted: Boolean) {
        subsystem.isRunning = false;
        subsystem.sinceWasRunningIntake = System.currentTimeMillis()
    }
}

class RunOuttake(private val subsystem: Intake) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.intakePower = 1.0
        subsystem.isIntake = false;
        subsystem.isRunning = true;
    }

    override fun end(interrupted: Boolean) {
        subsystem.isRunning = false;
    }
}