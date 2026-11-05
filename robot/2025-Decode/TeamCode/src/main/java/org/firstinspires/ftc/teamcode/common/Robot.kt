package org.firstinspires.ftc.teamcode.common

import com.arcrobotics.ftclib.command.CommandScheduler
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.bylazar.field.PanelsField
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.common.subsystems.AutoBrake
import org.firstinspires.ftc.teamcode.common.subsystems.BetterAutoSpiceRackControl
import org.firstinspires.ftc.teamcode.common.subsystems.Brake
import org.firstinspires.ftc.teamcode.common.subsystems.Drive
import org.firstinspires.ftc.teamcode.common.subsystems.Drivetrain
import org.firstinspires.ftc.teamcode.common.subsystems.EngageBrake
import org.firstinspires.ftc.teamcode.common.subsystems.EngagePark
import org.firstinspires.ftc.teamcode.common.subsystems.FullSpeedSpin
import org.firstinspires.ftc.teamcode.common.subsystems.Intake
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.common.subsystems.LockTurntable
import org.firstinspires.ftc.teamcode.common.subsystems.ManualRotateSpiceRack
import org.firstinspires.ftc.teamcode.common.subsystems.NewShootMotif
import org.firstinspires.ftc.teamcode.common.subsystems.Odometry
import org.firstinspires.ftc.teamcode.common.subsystems.OffsetSpiceRack
import org.firstinspires.ftc.teamcode.common.subsystems.PrepareMotif
import org.firstinspires.ftc.teamcode.common.subsystems.ReleaseBrake
import org.firstinspires.ftc.teamcode.common.subsystems.RunIntake
import org.firstinspires.ftc.teamcode.common.subsystems.RunShooter
import org.firstinspires.ftc.teamcode.common.subsystems.RunTransfer
import org.firstinspires.ftc.teamcode.common.subsystems.ShootMotif
import org.firstinspires.ftc.teamcode.common.subsystems.Shooter
import org.firstinspires.ftc.teamcode.common.subsystems.SpiceRack
import org.firstinspires.ftc.teamcode.common.subsystems.Transfer
import org.firstinspires.ftc.teamcode.common.subsystems.Turntable
import org.firstinspires.ftc.teamcode.common.subsystems.UnjamTransfer
import org.firstinspires.ftc.teamcode.io.ButtonType
import org.firstinspires.ftc.teamcode.io.GamepadIO
import org.firstinspires.ftc.teamcode.io.RobotIO
import org.firstinspires.ftc.teamcode.io.TelemetryIO
import java.util.function.BooleanSupplier
import kotlin.math.PI
import kotlin.math.round
import com.arcrobotics.ftclib.command.Robot as CommandRobot

enum class OpModeType {
    TELEOP,
    AUTO
}

class Robot(var hardware: RobotIO, var gamepad1: GamepadIO, var gamepad2: GamepadIO, var telemetry: TelemetryIO, val type: OpModeType, var hardwareMap: HardwareMap? = null) : CommandRobot() {
    val odometry = Odometry(this, type == OpModeType.AUTO)
    val drivetrain = Drivetrain(this)
    val intake = Intake(this)
    val spiceRack = SpiceRack(this)
    val shooter = Shooter(this)
    val transfer = Transfer(this)
    val turntable = Turntable(this)
    val brake = Brake(this)
    val limelight = Limelight(this)

    companion object {
        var curTeam = Limelight.Team.RED
        var isComingFromAuto = false
    }

    init {
        spiceRack.defaultCommand = BetterAutoSpiceRackControl(spiceRack)
        hardware.startIO()

        if (type == OpModeType.TELEOP) {
            initTeleop();
        } else {
            initAuto();
        }

        hardware.resetTimer()
    }

    fun initTeleop() {
        drivetrain.defaultCommand = Drive(drivetrain, gamepad1, gamepad2)
        brake.defaultCommand = AutoBrake(brake, this)


        // TODO: add button to set which goal to target (the Red goal is Tuple(-1.75, -1.75))
        gamepad1.getButton(ButtonType.DPadUp).toggleWhenPressed(LockTurntable(turntable))
        gamepad1.getButton(ButtonType.DPadLeft).toggleWhenPressed(OffsetSpiceRack(spiceRack, -1))
        gamepad1.getButton(ButtonType.DPadRight).toggleWhenPressed(OffsetSpiceRack(spiceRack, 1))
        gamepad1.getButton(ButtonType.Back).toggleWhenPressed(InstantCommand({ drivetrain.resetFieldCentric() }))

        gamepad1.getButton(ButtonType.LeftBumper).whenPressed(ReleaseBrake(brake))
        gamepad1.getButton(ButtonType.RightBumper).whenPressed(EngageBrake(brake))
        // AutoBrake Systems

        gamepad1.getButton(ButtonType.DPadDown).toggleWhenPressed(InstantCommand({
            curTeam = if (curTeam == Limelight.Team.RED) Limelight.Team.BLUE else Limelight.Team.RED
        }))

        gamepad1.getButton(ButtonType.Y).whenPressed(EngagePark(brake))
//        gamepad1.getButton(ButtonType.DPadRight).whenPressed(ShootMotif(spiceRack, hardware.limelightDetectedMotif()))



        gamepad2.getButton(ButtonType.A).toggleWhenPressed(RunShooter(shooter))
//        gamepad2.getButton(ButtonType.LeftBumper).whenPressed(InstantCommand({ odometry.recalibratePinpoint() }))//Up Manual
        gamepad2.getButton(ButtonType.Guide).whenPressed(UnjamTransfer(transfer))
//        gamepad2.getButton(ButtonType.Y).toggleWhenPressed(FullSpeedSpin(spiceRack))//.whenPressed(InstantCommand({ shooter.toggleManual()}))//Toggle Manual
//        gamepad2.getButton(ButtonType.DPadUp).whenPressed(InstantCommand({ shooter.increaseHoodAngle() }))
//        gamepad2.getButton(ButtonType.DPadDown).whenPressed(InstantCommand({ shooter.decreaseHoodAngle() }))

        gamepad2.getButton(ButtonType.B).toggleWhenPressed(RunTransfer(transfer))

        // Manual SpiceRack control - disables autoindex when used
        gamepad2.getButton(ButtonType.DPadLeft).whenPressed(ManualRotateSpiceRack(spiceRack, -2))
        gamepad2.getButton(ButtonType.DPadRight).whenPressed(ManualRotateSpiceRack(spiceRack, 2))

        gamepad2.getButton(ButtonType.LeftBumper).whenPressed(ManualRotateSpiceRack(spiceRack, 1))

//        gamepad2.getButton(ButtonType.DPadLeft).whenPressed(InstantCommand({ shooter.decreaseManualRpm() }))
//        gamepad2.getButton(ButtonType.DPadRight).whenPressed(InstantCommand({ shooter.increaseManualRpm() }))
//        gamepad2.getButton(ButtonType.DPadUp).whenPressed(InstantCommand({ shooter.increaseHoodAngle(); }))
//        gamepad2.getButton(ButtonType.DPadDown).whenPressed(InstantCommand({ shooter.decreaseHoodAngle(); }))

        gamepad2.getButton(ButtonType.Back).whenPressed(InstantCommand({ odometry.resetPos(); odometry.recalibratePinpoint(); drivetrain.autoSetAutoCentric() }))
        gamepad2.getButton(ButtonType.Start).whenPressed(InstantCommand({ shooter.toggleIdleMode() }))
        gamepad2.getButton(ButtonType.X).toggleWhenPressed(RunIntake(intake))
//        gamepad2.getButton(ButtonType.DPadUp).whenPressed(InstantCommand({ intake.isIntake = !intake.isIntake }))
//        gamepad2.getButton(ButtonType.LeftBumper).whenPressed(InstantCommand({ spiceRack.ChangeStartOffset()}))
//        gamepad2.getButton(ButtonType.RightBumper).whenPressed(InstantCommand({ spiceRack.manualMode = false }))
        // Shooting: hold RB to prep (shooter spins up immediately, transfer waits for motif prep), press Y to cycle
        gamepad2.getButton(ButtonType.RightBumper).whileHeld(RunShooter(shooter))
        val prepareCommand = SequentialCommandGroup(
            InstantCommand({}, intake),
            InstantCommand({ spiceRack.manualMode = true }),
            PrepareMotif(spiceRack, scheduleTransfer = false)
        )
        gamepad2.getButton(ButtonType.RightBumper).whenPressed(
            InstantCommand({ prepareCommand.schedule() })
        )
        gamepad2.getButton(ButtonType.RightBumper).whenReleased(InstantCommand({
            prepareCommand.cancel()
            InstantCommand({}, transfer).schedule()
            spiceRack.manualMode = false
            spiceRack.overrideSpiceRack = false
        }))
        gamepad2.getButton(ButtonType.Y).and(gamepad2.getButton(ButtonType.RightBumper)).toggleWhenActive(
            SequentialCommandGroup(
                NewShootMotif(spiceRack)
            )
        )
//        gamepad2.getButton(ButtonType.Y).toggleWhenPressed(FullSpeedSpin(spiceRack))
    }

    fun initAuto() {
        isComingFromAuto = true
    }

    var lastNanos = System.currentTimeMillis()
    val loopNanos = 1_000_000.0/150.0
    override fun run() {
//        val currentNanos = System.currentTimeMillis()
//        if (currentNanos-lastNanos < loopNanos) {
//            Thread.sleep(((loopNanos-(currentNanos-lastNanos))/1000.0).toLong())
//        }
//        lastNanos = currentNanos

        gamepad1.tick()
        gamepad2.tick()

        hardware.tick()
        telemetry.addData("Team", curTeam)

        CommandScheduler.getInstance().run();

        telemetry.update()
        PanelsField.field.update()

        // TODO: Add this back
//        hardware.timeStep(1.0/Constants.targetUpdateFrequency)
    }

    fun stop() {
        try {
            telemetry.stopTelemetry()
        } catch (e: Exception) {
            e.printStackTrace()
        }
        try {
            hardware.stopIO()
        } catch (e: Exception) {
            e.printStackTrace()
        }
        try {
            this.reset()
        } catch (e: Exception) {
            e.printStackTrace()
        }
    }

}