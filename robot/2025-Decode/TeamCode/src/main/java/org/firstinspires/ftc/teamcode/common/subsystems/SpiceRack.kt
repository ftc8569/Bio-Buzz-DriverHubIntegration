package org.firstinspires.ftc.teamcode.common.subsystems

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.ConditionalCommand
import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.ParallelRaceGroup
import com.arcrobotics.ftclib.command.PerpetualCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.SubsystemBase
import com.arcrobotics.ftclib.command.WaitCommand
import com.arcrobotics.ftclib.command.WaitUntilCommand
import com.arcrobotics.ftclib.controller.PIDFController
import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.paths.PathChain
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import dev.frozenmilk.util.graph.rule.optionalDependsOn
import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.io.TelemetryGroups
import org.firstinspires.ftc.teamcode.pedroPathing.FollowPedroPath
import org.firstinspires.ftc.teamcode.pedroPathing.Pathing
import kotlin.math.absoluteValue
import kotlin.math.round
import kotlin.math.roundToInt
import kotlin.math.sign

enum class BallColor {
    Green,
    Purple,
    Empty,
}

class SpiceRack(val robot: Robot) : SubsystemBase() {
    private val pidfController: PIDFController = PIDFController(
        SpiceRackConstants.SPICE_RACK_PID_LOAD.p,
        SpiceRackConstants.SPICE_RACK_PID_LOAD.i,
        SpiceRackConstants.SPICE_RACK_PID_LOAD.d,
        0.0
    )

    private var startingPos = 0.0; //robot.hardware.spiceRackPos().toDouble();
    var targetRot: Int = 0
    var currentRot: Double = 0.0
    var lastCurrentRot: Double = 0.0
    private var motif = robot.hardware.limelightDetectedMotif()

    // Manual mode flag - when true, AutoIndex is disabled
    var manualMode: Boolean = false

    companion object {
        var slotColors = arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty);
        var savedCurrentRot: Double = 0.0
    }

    init {
        if (robot.type == OpModeType.AUTO) {
            slotColors = arrayOf(BallColor.Green, BallColor.Purple, BallColor.Purple)
            SpiceRackConstants.SPICE_RACK_PID_LOAD.p = SpiceRackConstants.p
        } else if (Robot.isComingFromAuto) {
            currentRot = savedCurrentRot
            SpiceRackConstants.SPICE_RACK_PID_LOAD.p = SpiceRackConstants.p
        }
    }

    @Configurable
    object SpiceRackConstants {
        var p: Double = 0.50

        var SPICE_RACK_PID_LOAD: PIDFCoefficients = PIDFCoefficients(p, 0.00, 0.000, 0.045)

        // skipping or something correction-ish
        var MOTOR_TICKS_TO_GENEVA_TICK = 145.1;

        // Color detection stability
        var MAX_SPEED_FOR_COLOR_UPDATE = 10000.0  // Don't update color if moving faster than this
        var EMPTY_READ_COUNT_THRESHOLD = 2  // Require this many consecutive empty reads to clear a slot

        var SETTLE_TIME = 0.050

        var BRAKE_ZONE = 0.3  // Start braking this many rotations before setpoint
    }

    // Track consecutive empty reads per slot for debouncing
    private val emptyReadCounts = intArrayOf(0, 0, 0)

    private fun updateBallColor() {
        val slotToUpdate = getSlotInFrontOfColorSensor()
        robot.telemetry.addData("Slot To Update", slotToUpdate)
        if (slotToUpdate == -1) return

        // Don't update color while Geneva is moving - can get bad reads
        if (speed.absoluteValue > SpiceRackConstants.MAX_SPEED_FOR_COLOR_UPDATE) {
            robot.telemetry.addData("Color Update", "Skipped (moving)")
            return
        }

        val detectedColors = robot.hardware.colorSensorRGBA()
        val red = detectedColors.red * 255
        val green = detectedColors.green * 255
        val blue = detectedColors.blue * 255
        val alpha = detectedColors.alpha * 255
        robot.telemetry.addData("Slot to Update", slotToUpdate, TelemetryGroups.SPICERACK)
        robot.telemetry.addData("Red", red, TelemetryGroups.SPICERACK)
        robot.telemetry.addData("Green", green, TelemetryGroups.SPICERACK)
        robot.telemetry.addData("Blue", blue, TelemetryGroups.SPICERACK);
        robot.telemetry.addData("Alpha", alpha, TelemetryGroups.SPICERACK);

        // Determine what color we're seeing
        val detectedColor: BallColor = if (alpha > 15) {
            if (green > blue && green > red * 2.0) {
                BallColor.Green
            } else if (blue > green && blue > red) {
                BallColor.Purple
            } else {
                BallColor.Empty
            }
        } else {
            BallColor.Empty
        }

        // Update slot color with debouncing for Empty reads
        if (detectedColor != BallColor.Empty) {
            // Immediately update if we see a ball - no debouncing needed
            slotColors[slotToUpdate] = detectedColor
            emptyReadCounts[slotToUpdate] = 0
        } else {
            // Debounce empty reads - require multiple consecutive empty reads
            emptyReadCounts[slotToUpdate]++
            if (emptyReadCounts[slotToUpdate] >= SpiceRackConstants.EMPTY_READ_COUNT_THRESHOLD) {
                slotColors[slotToUpdate] = BallColor.Empty
            }
        }
        robot.telemetry.addData("Empty Read Count", emptyReadCounts[slotToUpdate], TelemetryGroups.SPICERACK)
    }

    fun getWrappedRot(rot: Double): Double {
        var wrapped = rot
        while (wrapped >= 6.0) {
            wrapped -= 6.0
        }
        while (wrapped < 0.0) {
            wrapped += 6.0
        }
        return wrapped
    }

    private val slotLockTolerance = 0.20;
    fun getSlotInFrontOfColorSensor(): Int {
        val wrappedRot = getWrappedRot(currentRot)

        if (wrappedRot > 6-slotLockTolerance || wrappedRot < 0+slotLockTolerance) {
            return 0;
        }
        if (wrappedRot > 2-slotLockTolerance && wrappedRot < 2+slotLockTolerance) {
            return 1;
        }
        if (wrappedRot > 4-slotLockTolerance && wrappedRot < 4+slotLockTolerance) {
            return 2;
        }

        return -1
    }

    fun getSlotAtShooter(): Int {
        val wrappedRot = getWrappedRot(currentRot)
        // Shooting positions: slot 0 = rotation 3, slot 1 = rotation 5, slot 2 = rotation 1
        val shootingPositions = arrayOf(3.0, 5.0, 1.0)
        for (i in 0..2) {
            if ((wrappedRot - shootingPositions[i]).absoluteValue < 0.3) {
                return i
            }
        }
        return -1
    }

    fun angleError(): Double {
        val mod = 6.0
        val currentWrapped = ((currentRot % mod) + mod) % mod
        var err = (targetRot - currentWrapped) % mod
        if (err <= -mod / 2.0) err += mod
        else if (err > mod / 2.0) err -= mod
        return err.absoluteValue
    }

    // Call this after transfer completes to mark the shot slot as empty
    fun clearSlotAtShooter() {
        val slot = getSlotAtShooter()
        if (slot != -1) {
            slotColors[slot] = BallColor.Empty
            emptyReadCounts[slot] = SpiceRackConstants.EMPTY_READ_COUNT_THRESHOLD  // Already confirmed empty
            robot.telemetry.addData("Cleared Slot", slot, TelemetryGroups.SPICERACK)
        }
    }

    fun getSlotsWithColor(color: BallColor): IntArray {
        val slotsOfColor = mutableListOf<Int>()
        for ((i, slot) in slotColors.withIndex()) {
            if (slot == color) {
                slotsOfColor.add(i)
            }
        }
        return slotsOfColor.toIntArray()
    }

    var speed = 0.0
    var lastOutput = 0.0

    var sinceJammed = 0L
    var overrideSpiceRack = false

    // Preemptive braking state to prevent Geneva overshoot
    private var lastTargetRot: Int = -1
    private var brakingActive = false
    private var brakeExhausted = false
    private var approachSign = 0.0

    // Speed sampling at ~10ms intervals to avoid noisy readings at high loop rates
    private var speedSampleTime = System.nanoTime()
    private var speedSampleRot = 0.0

    var artifactsToShoot: Int = 0

    var lastTime = System.nanoTime()
    override fun periodic(){
        val newTime = System.nanoTime()
        val dt = (newTime-lastTime)/1.0e9
        lastTime = newTime

        savedCurrentRot = currentRot

        updateBallColor()

        if(motif == null) motif = robot.hardware.limelightDetectedMotif()
        lastCurrentRot = currentRot
        currentRot = ((robot.hardware.spiceRackPos().toDouble()-startingPos) / SpiceRackConstants.MOTOR_TICKS_TO_GENEVA_TICK)
        robot.telemetry.addData("SpiceRack Target Rotation", targetRot, TelemetryGroups.SPICERACK);
        robot.telemetry.addData("SpiceRack Current Rotation", currentRot, TelemetryGroups.SPICERACK);

        // Update speed only every 10ms so encoder resolution doesn't cause false zeros
        val speedDt = (newTime - speedSampleTime) / 1.0e9
        if (speedDt >= 0.050) {
            speed = (currentRot - speedSampleRot) / speedDt
            speedSampleRot = currentRot
            speedSampleTime = newTime
        }

        robot.telemetry.addData("Spice Rack", slotColors[0].name + ", " + slotColors[1].name + ", " + slotColors[2].name, TelemetryGroups.SPICERACK);

        this.pidfController.p = SpiceRackConstants.SPICE_RACK_PID_LOAD.p * (12.0/robot.hardware.getHubVoltage()).coerceAtLeast(1.0);
        this.pidfController.i = SpiceRackConstants.SPICE_RACK_PID_LOAD.i * (12.0/robot.hardware.getHubVoltage()).coerceAtLeast(1.0);
        this.pidfController.d = SpiceRackConstants.SPICE_RACK_PID_LOAD.d * (12.0/robot.hardware.getHubVoltage()).coerceAtLeast(1.0);

        //Wrapping so that it goes 5 --> 0 (+1 step) instead 5 --> 4 ... --> 0 (-5 Steps)
        val mod = 6.0
        val currentWrapped = ((currentRot % mod) + mod) % mod
        val targetWrapped = targetRot

        // shortest signed error in (-3..+3]
        var err = (targetWrapped - currentWrapped) % mod
        if (err <= -mod / 2.0) err += mod
        else if (err > mod / 2.0) err -= mod

        // choose an absolute target near where we are now
        val targetAbsNear = currentRot + err

        var output = pidfController.calculate(currentRot, targetAbsNear)
        output += output.sign * SpiceRackConstants.SPICE_RACK_PID_LOAD.f
        lastOutput = output

        // Reset braking state when target changes
        if (targetRot != lastTargetRot) {
            brakingActive = false
            brakeExhausted = false
            lastTargetRot = targetRot
        }

        val absErr = err.absoluteValue

        // Enter brake phase on first approach into the brake zone
        if (!brakingActive && !brakeExhausted && absErr < SpiceRackConstants.BRAKE_ZONE) {
            brakingActive = true
            approachSign = err.sign
        }

        // Detect overshoot or full stop: exit brake phase
        if (brakingActive && ((err.sign != approachSign && err.sign != 0.0) || speed == 0.0)) {
            brakingActive = false
            brakeExhausted = true  // Don't re-brake, let PID handle the rest
        }

        if (!overrideSpiceRack) {
            robot.hardware.spiceRack = if (brakingActive) 0.0 else output.coerceIn(-1.0, 1.0)
        }
        robot.telemetry.addData("SpiceRack", robot.hardware.spiceRack, TelemetryGroups.SPICERACK)

//        robot.hardware.spiceRack = 0.0
        robot.telemetry.addData("Spice Rack Ticks", robot.hardware.spiceRackPos(), TelemetryGroups.SPICERACK)
        robot.telemetry.addData("SpiceRack Exec ms", (System.nanoTime() - newTime) / 1e6, TelemetryGroups.SPICERACK)
    }
}

class FullSpeedSpin(private val subsystem: SpiceRack) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.overrideSpiceRack = true
        subsystem.robot.hardware.spiceRack = 0.4
    }

    override fun end(interrupted: Boolean) {
        subsystem.overrideSpiceRack = false
        subsystem.robot.hardware.spiceRack = 0.0
    }

    override fun isFinished(): Boolean {
        return false
    }
}

class OffsetSpiceRack(private val subsystem: SpiceRack, private val positions: Int) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        val offset = (positions + 6) % 6;
        subsystem.targetRot = (subsystem.targetRot+offset) % 6
    }

    override fun isFinished(): Boolean {
        return subsystem.angleError() < 0.25
    }
}

/**
 * Manually rotate the SpiceRack by the specified number of positions.
 * This command enables manual mode (disabling autoindex) and rotates the spicerack.
 */
class ManualRotateSpiceRack(private val subsystem: SpiceRack, private val positions: Int) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        // Enable manual mode to disable autoindex
        subsystem.manualMode = true
        // Rotate by the specified positions
        val offset = (positions + 6) % 6
        subsystem.targetRot = (subsystem.targetRot + offset) % 6
    }

    override fun isFinished(): Boolean {
        return subsystem.angleError() < 0.25
    }
}

class SetSpiceRackPos(private val subsystem: SpiceRack, private val slot: Int, private val forIntake: Boolean = false) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.targetRot = slot*2 + if (forIntake) { 0 } else { 1 }
    }

    override fun isFinished(): Boolean {
        return subsystem.angleError() < 0.25
    }
}

class SpinFullRotation(private val subsystem: SpiceRack) : CommandBase() {
    private var startTimeMs = 0L
    private var positionsCompleted = 0
    private var startingTarget = 0
    private var lastWasInRange = false
    private var sinceEnteredRange = 0L
    var elapsedMs = 0.0
        private set

    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        startTimeMs = System.currentTimeMillis()
        positionsCompleted = 0
        startingTarget = subsystem.targetRot
        lastWasInRange = false
        sinceEnteredRange = 0L
        elapsedMs = 0.0
        advanceTarget()
    }

    private fun advanceTarget() {
        subsystem.targetRot = (startingTarget + positionsCompleted + 1) % 6
    }

    private fun settleError(): Double {
        val currentWrapped = subsystem.getWrappedRot(subsystem.currentRot)
        val target = subsystem.targetRot.toDouble()
        var err = (target - currentWrapped) % 6.0
        if (err <= -3.0) err += 6.0
        else if (err > 3.0) err -= 6.0
        return err.absoluteValue
    }

    override fun execute() {
        val inRange = settleError() < 0.25
        if (inRange && !lastWasInRange) {
            sinceEnteredRange = System.currentTimeMillis()
        }
        lastWasInRange = inRange

        if (lastWasInRange && (System.currentTimeMillis() - sinceEnteredRange) / 1000.0 > SpiceRack.SpiceRackConstants.SETTLE_TIME) {
            positionsCompleted++
            if (positionsCompleted < 6) {
                lastWasInRange = false
                sinceEnteredRange = 0L
                advanceTarget()
            }
        }

        subsystem.robot.telemetry.addData("Full Rotation Progress", "$positionsCompleted / 6")
        subsystem.robot.telemetry.addData("Full Rotation Elapsed (ms)", System.currentTimeMillis() - startTimeMs)
    }

    override fun isFinished(): Boolean {
        return positionsCompleted >= 6
    }

    override fun end(interrupted: Boolean) {
        elapsedMs = (System.currentTimeMillis() - startTimeMs).toDouble()
    }
}

class SpinFullCycle(private val subsystem: SpiceRack, private val forShooting: Boolean = false) : CommandBase() {
    private var startRot = 0.0

    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        startRot = subsystem.currentRot
        subsystem.overrideSpiceRack = true
        subsystem.robot.hardware.spiceRack = if (forShooting) { if (subsystem.robot.shooter.distanceFromGoal > 2.1 || subsystem.robot.hardware.getHubVoltage() < 11.0) { 0.20 } else { 0.45 } } else { 1.0 }
        SpiceRack.slotColors = arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty)
    }

    override fun execute() {
        subsystem.robot.telemetry.addData("FullCycle Progress", subsystem.currentRot - startRot)
    }

    override fun isFinished(): Boolean {
        return (subsystem.currentRot - startRot) >= 6.0
    }

    override fun end(interrupted: Boolean) {
        subsystem.overrideSpiceRack = false
        subsystem.robot.hardware.spiceRack = 0.0
        // Sync targetRot so PID resumes cleanly at the current position
        subsystem.targetRot = subsystem.getWrappedRot(subsystem.currentRot).roundToInt() % 6
    }
}

class PrepareMotif(private val subsystem: SpiceRack, private val scheduleTransfer: Boolean = true) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        val motif = subsystem.robot.hardware.limelightDetectedMotif()
        val greenSlot = if (motif == Limelight.Motif.PPG) {
            2
        } else {
            if (motif == Limelight.Motif.PGP) {
                1
            } else {
                0
            }
        }

        var greenActualSlot = SpiceRack.slotColors.indexOf(BallColor.Green);

        subsystem.artifactsToShoot = if (SpiceRack.slotColors[(greenActualSlot+1)%3] != BallColor.Empty) {
            3
        } else if (
            SpiceRack.slotColors[(greenActualSlot+2)%3] != BallColor.Empty
        ) {
            2
        } else {
            1
        }

        subsystem.targetRot = ((greenActualSlot - greenSlot + 1 + 3)%3)*2
    }

    override fun isFinished(): Boolean {
        val finished = subsystem.angleError() < 0.25

        if (finished) (
            TransferArtifact(subsystem.robot.transfer).schedule()
        )

        return finished
    }

}

class NewShootMotif(private val subsystem: SpiceRack) : SequentialCommandGroup() {
    init {
        addCommands(
            SequentialCommandGroup(
                InstantCommand({
                    SpiceRack.slotColors = arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty)
                }),
                ConditionalCommand(
                    SequentialCommandGroup(
                        WaitUntilCommand { subsystem.robot.shooter.isUpToSpeed && subsystem.robot.turntable.isAngledCorrectly },
                        SpinFullCycle(subsystem, forShooting = true)
                    ),
                    SequentialCommandGroup(
                        WaitUntilCommand { subsystem.robot.shooter.isUpToSpeed && subsystem.robot.turntable.isAngledCorrectly },
                        OffsetSpiceRack(subsystem, 2),
                        WaitUntilCommand { subsystem.robot.shooter.isUpToSpeed && subsystem.robot.turntable.isAngledCorrectly },
                        OffsetSpiceRack(subsystem, 2),
                        WaitUntilCommand { subsystem.robot.shooter.isUpToSpeed && subsystem.robot.turntable.isAngledCorrectly },
                        OffsetSpiceRack(subsystem, 2),
                    )
                    ,
                    {
                        true//subsystem.robot.hardware.getHubVoltage() > 11.0 && subsystem.robot.shooter.distanceFromGoal < 2.4
                    }
                )
            ),
            InstantCommand({
                SpiceRack.slotColors = arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty)
                subsystem.overrideSpiceRack = false
                InstantCommand({}, subsystem.robot.transfer).schedule()
            })
        )
        addRequirements(subsystem)
    }
}

class PrepareArtifactColorForShooter(private val subsystem: SpiceRack, private val color: BallColor) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    var prematureFinish = false
    var lastWasInRange = false
    var sinceEnteredRange = System.currentTimeMillis()

    override fun initialize() {
        var targetSlot = -1;
        // find slot with color
        for ((i, slot) in SpiceRack.slotColors.withIndex()) {
            // desire the correct color
            if (slot == color) {
                targetSlot = i
                break
            // alternatively pick a non empty slot
            } else if (slot != BallColor.Empty) {
                targetSlot = i
            }
        }

        if (targetSlot == -1) {
            prematureFinish = true
            return
        }

        subsystem.targetRot = subsystem.getWrappedRot(targetSlot*2.0 - 3).roundToInt()
    }

    override fun execute() {
        val isInRangeCheck = isInRange();
        if (isInRangeCheck && !lastWasInRange) {
            sinceEnteredRange = System.currentTimeMillis()
        }
        lastWasInRange = isInRangeCheck
    }

    fun isInRange(): Boolean {
        return ((subsystem.getWrappedRot(subsystem.currentRot)-subsystem.targetRot).absoluteValue < 0.25)
    }

    override fun isFinished(): Boolean {
        return (lastWasInRange) || prematureFinish
    }
}

class AutoIndex(private val subsystem: SpiceRack) : CommandBase() {
    init {
        addRequirements(subsystem)
    }

    var prematureFinish = false

    override fun initialize() {}

    override fun execute() {
        // Skip autoindex when in manual mode
        if (subsystem.manualMode) {
            return
        }

        if (subsystem.targetRot % 2 == 1) {
            subsystem.targetRot -= 1
        }
        if (SpiceRack.slotColors[subsystem.targetRot / 2] == BallColor.Empty) return
        val emptySlots = subsystem.getSlotsWithColor(BallColor.Empty);
        if (emptySlots.isEmpty()) return
        subsystem.targetRot = emptySlots[0] * 2

    }

    override fun isFinished(): Boolean {
        return prematureFinish
    }
}

class ShootMotif(subsystem: SpiceRack) : SequentialCommandGroup() {
    init {
        val motif = subsystem.robot.hardware.limelightDetectedMotif()
        val motifOrder = if (motif == Limelight.Motif.PPG) {
            arrayOf(BallColor.Purple, BallColor.Purple, BallColor.Green)
        } else {
            if (motif == Limelight.Motif.PGP) {
                arrayOf(BallColor.Purple, BallColor.Green, BallColor.Purple)
            } else {
                arrayOf(BallColor.Green, BallColor.Purple, BallColor.Purple)
            }
        }
        addCommands(
            SetSpiceRackPos(subsystem, (subsystem.targetRot + 0)%3, false),
            SetSpiceRackPos(subsystem, (subsystem.targetRot + 1)%3, false),
            SetSpiceRackPos(subsystem, (subsystem.targetRot + 2)%3, false),
        )
        addRequirements(subsystem)
    }
}

class ShootAll(subsystem: SpiceRack) : SequentialCommandGroup() {
    init {
        addCommands(
            SetSpiceRackPos(subsystem, 0, false),
            RunTransfer(subsystem.robot.transfer),
            SetSpiceRackPos(subsystem, 1, false),
            RunTransfer(subsystem.robot.transfer),
            SetSpiceRackPos(subsystem, 2, false),
            RunTransfer(subsystem.robot.transfer)
        )
        addRequirements(subsystem, subsystem.robot.transfer)
    }
}

class BetterAutoSpiceRackControl(private val subsystem: SpiceRack): SequentialCommandGroup() {
    init {
        addCommands(
            PerpetualCommand(
                AutoIndex(subsystem),
            )
        )
        addRequirements(subsystem)
    }
}

class CollectArtifactAutoPath(private val robot: Robot, private val pathing: Pathing, private val path: PathChain): SequentialCommandGroup() {
    init {
        addCommands(
            ParallelRaceGroup(
                SequentialCommandGroup(
                    FollowPedroPath(pathing, path, 0.35),
//                    WaitCommand(750)
                ),
                RunIntake(robot.intake),
                AutoIndex(robot.spiceRack)
            )
        )
        addRequirements(pathing, robot.intake, robot.spiceRack)
    }
}

class CollectArtifactAutoPathStopping(private val robot: Robot, private val pathing: Pathing, private val path0: PathChain, private val path1: PathChain, private val path2: PathChain): SequentialCommandGroup() {
    init {
        addCommands(
            ParallelRaceGroup(
                SequentialCommandGroup(
                    FollowPedroPath(pathing, path0, 0.5),
//                    WaitCommand(250),
                    FollowPedroPath(pathing, path1, 0.5),
//                    WaitCommand(250),
                    FollowPedroPath(pathing, path2, 0.5),
//                    WaitCommand(250),
                ),
                RunIntake(robot.intake),
                AutoIndex(robot.spiceRack)
            )
        )
        addRequirements(pathing, robot.intake, robot.spiceRack)
    }
}

class ShootMotifAutoPath(private val robot: Robot, private val pathing: Pathing, private val path: PathChain): SequentialCommandGroup() {
    init {
        addCommands(
            SequentialCommandGroup(
                FollowPedroPath(pathing, path).alongWith(
                    PrepareMotif(robot.spiceRack).raceWith(RunIntake(robot.intake)),
                ),
                NewShootMotif(robot.spiceRack)
            ).raceWith(
                RunShooter(robot.shooter)
            )
        )
        addRequirements(pathing, robot.spiceRack, robot.turntable, robot.shooter)
    }
}

class PickUpShootGroup(private val robot: Robot, private val pathing: Pathing, private val pickUpPath: PathChain, private val moveToShootZonePath: PathChain): SequentialCommandGroup() {
    init {
        addCommands(
            CollectArtifactAutoPath(robot, pathing, pickUpPath),
            ShootMotifAutoPath(robot, pathing, moveToShootZonePath)
        )
        addRequirements(robot.intake, robot.spiceRack, pathing, robot.shooter, robot.turntable)
    }
}

class PickUpShootGroupWithStoppage(private val robot: Robot, private val pathing: Pathing, private val pickUpPath0: PathChain, private val pickUpPath1: PathChain, private val pickUpPath2: PathChain, private val moveToShootZonePath: PathChain): SequentialCommandGroup() {
    init {
        addCommands(
            CollectArtifactAutoPathStopping(robot, pathing, pickUpPath0, pickUpPath1, pickUpPath2),
            ShootMotifAutoPath(robot, pathing, moveToShootZonePath)
        )
        addRequirements(robot.intake, robot.spiceRack, pathing, robot.shooter, robot.turntable)
    }
}

class LAutoSpiceRackControl(private val subsystem: SpiceRack) : CommandBase() {
    private var previousSlotColors = arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty)
    private var wasTransferRunning = false
    private var colorStableTime = 0L
    private val COLOR_STABLE_THRESHOLD_MS = 150
    private var hasPositionedForShooting = false
    private var hasPositionedForIntaking = false
    private var motifSequenceIndex = 0  // Track position in motif (0, 1, or 2)

    init {
        addRequirements(subsystem)
    }

    override fun initialize() {
        subsystem.targetRot = 0
        hasPositionedForShooting = false
        hasPositionedForIntaking = false
        motifSequenceIndex = 0
    }

    override fun execute() {
        val intake = subsystem.robot.intake
        val shooter = subsystem.robot.shooter

        when {
            shooter.isRunning -> {
                hasPositionedForIntaking = false  // Reset when switching to shooting mode
                if (!hasPositionedForShooting) {
                    motifSequenceIndex = 0  // Reset motif sequence when starting to shoot
                }
                handleShooting()
            }
            intake.isRunning && intake.isIntake -> {
                hasPositionedForShooting = false  // Reset when switching to intake mode
                motifSequenceIndex = 0
                handleIntaking()
            }
            else -> {
                hasPositionedForShooting = false  // Reset when idle
                hasPositionedForIntaking = false
                motifSequenceIndex = 0
            }
        }

        // Only update previousSlotColors when not debouncing
        if (colorStableTime == 0L) {
            previousSlotColors = SpiceRack.slotColors.copyOf()
        }

        subsystem.robot.telemetry.addData("SpiceRack Mode",
            when {
                subsystem.robot.shooter.isRunning -> "SHOOTING"
                subsystem.robot.intake.isRunning && subsystem.robot.intake.isIntake -> "INTAKING"
                else -> "IDLE"
            },
            TelemetryGroups.SPICERACK
        )
        subsystem.robot.telemetry.addData("SpiceRack Slot Colors",
            SpiceRack.slotColors.joinToString { it.name },
            TelemetryGroups.SPICERACK
        )
        subsystem.robot.telemetry.addData("Transfer Running", wasTransferRunning, TelemetryGroups.SPICERACK)
    }

    private fun handleIntaking() {
        // First, ensure we're at an intake position (even rotation)
        if (!hasPositionedForIntaking) {
            val currentSlot = subsystem.getSlotInFrontOfColorSensor()
            if (currentSlot == -1) {
                // Not at an intake position, move to nearest empty intake slot
                subsystem.robot.telemetry.addData("Auto: Moving to intake position", true, TelemetryGroups.SPICERACK)
                moveToIntakePosition()
                hasPositionedForIntaking = true
                return
            } else {
                hasPositionedForIntaking = true
            }
        }

        // Now monitor for new balls
        val ballDetected = detectNewBall()
        subsystem.robot.telemetry.addData("Auto: Ball Detected", ballDetected, TelemetryGroups.SPICERACK)
        if (ballDetected) {
            subsystem.robot.telemetry.addData("Auto: Rotating to next empty slot", true, TelemetryGroups.SPICERACK)
            rotateToNextEmptySlot()
            hasPositionedForIntaking = false  // Reset so we check position again after rotation
        }
    }

    private fun moveToIntakePosition() {
        val emptySlots = subsystem.getSlotsWithColor(BallColor.Empty)
        val targetSlot = if (emptySlots.isNotEmpty()) {
            emptySlots.first()  // Move to first empty slot
        } else {
            0  // If all full, just move to slot 0
        }
        subsystem.targetRot = subsystem.getWrappedRot(targetSlot * 2.0).roundToInt()
        subsystem.robot.telemetry.addData("Auto: Moving to intake slot", targetSlot, TelemetryGroups.SPICERACK)
    }

    private fun handleShooting() {
        val transfer = subsystem.robot.transfer

        // Detect when transfer just completed
        if (wasTransferRunning) {
            subsystem.robot.telemetry.addData("Auto: Transfer completed, repositioning", true)
            subsystem.clearSlotAtShooter()  // Mark the shot slot as empty
            motifSequenceIndex++  // Move to next ball in motif sequence
            hasPositionedForShooting = false  // Reset flag so we reposition
        }

        // Position next ball if we haven't positioned yet or if we just finished a transfer
        if (!hasPositionedForShooting) {
            subsystem.robot.telemetry.addData("Auto: Positioning for shooting", true)
            positionNextBallForShooting()
            hasPositionedForShooting = true
        }
    }

    private fun detectNewBall(): Boolean {
        val slot = subsystem.getSlotInFrontOfColorSensor()
        subsystem.robot.telemetry.addData("Auto: Current Slot", slot, TelemetryGroups.SPICERACK)
        if (slot == -1) return false

        val currentColor = SpiceRack.slotColors[slot]
        val wasEmpty = previousSlotColors[slot] == BallColor.Empty
        val nowFilled = currentColor != BallColor.Empty

        subsystem.robot.telemetry.addData("Auto: Was Empty", wasEmpty, TelemetryGroups.SPICERACK)
        subsystem.robot.telemetry.addData("Auto: Now Filled", nowFilled, TelemetryGroups.SPICERACK)
        subsystem.robot.telemetry.addData("Auto: Color Stable Time",
            if (colorStableTime == 0L) "0" else "${System.currentTimeMillis() - colorStableTime}ms", TelemetryGroups.SPICERACK)

        if (wasEmpty && nowFilled) {
            if (colorStableTime == 0L) {
                colorStableTime = System.currentTimeMillis()
            } else if (System.currentTimeMillis() - colorStableTime > COLOR_STABLE_THRESHOLD_MS) {
                colorStableTime = 0L
                return true
            }
        } else {
            colorStableTime = 0L
        }

        return false
    }

    private fun rotateToNextEmptySlot() {
        val emptySlots = subsystem.getSlotsWithColor(BallColor.Empty)
        subsystem.robot.telemetry.addData("Auto: Empty Slots", emptySlots.joinToString(), TelemetryGroups.SPICERACK)
        if (emptySlots.isEmpty()) {
            subsystem.robot.telemetry.addData("Auto: All Slots Full", true, TelemetryGroups.SPICERACK)
            return
        }

        val currentSlot = subsystem.getSlotInFrontOfColorSensor()
        val nextSlot = if (currentSlot != -1) {
            emptySlots.firstOrNull { it > currentSlot } ?: emptySlots.first()
        } else {
            emptySlots.first()
        }

        val newTargetRot = subsystem.getWrappedRot(nextSlot * 2.0).roundToInt()
        subsystem.robot.telemetry.addData("Auto: Next Slot", nextSlot, TelemetryGroups.SPICERACK)
        subsystem.robot.telemetry.addData("Auto: New Target Rot", newTargetRot, TelemetryGroups.SPICERACK)
        subsystem.targetRot = newTargetRot
    }

    private fun getMotifColorSequence(motif: Limelight.Motif?): Array<BallColor> {
        return when (motif) {
            Limelight.Motif.PPG -> arrayOf(BallColor.Purple, BallColor.Purple, BallColor.Green)
            Limelight.Motif.PGP -> arrayOf(BallColor.Purple, BallColor.Green, BallColor.Purple)
            Limelight.Motif.GPP -> arrayOf(BallColor.Green, BallColor.Purple, BallColor.Purple)
            else -> arrayOf(BallColor.Empty, BallColor.Empty, BallColor.Empty)  // No motif
        }
    }

    private fun positionNextBallForShooting() {
        val currentSlotAtShooter = subsystem.getSlotAtShooter()
        subsystem.robot.telemetry.addData("Auto: Slot at Shooter", currentSlotAtShooter, TelemetryGroups.SPICERACK)

        // Get the detected motif and desired color for this position
        val detectedMotif = subsystem.robot.hardware.limelightDetectedMotif()
        val motifSequence = getMotifColorSequence(detectedMotif)
        val desiredColor = if (motifSequenceIndex < 3) motifSequence[motifSequenceIndex] else BallColor.Empty

        subsystem.robot.telemetry.addData("Auto: Detected Motif", detectedMotif?.name ?: "None", TelemetryGroups.SPICERACK)
        subsystem.robot.telemetry.addData("Auto: Motif Index", motifSequenceIndex, TelemetryGroups.SPICERACK)
        subsystem.robot.telemetry.addData("Auto: Desired Color", desiredColor.name, TelemetryGroups.SPICERACK)

        var selectedSlot = -1

        // Try to find a ball matching the desired motif color
        if (desiredColor != BallColor.Empty) {
            for (i in 0..2) {
                if (SpiceRack.slotColors[i] == desiredColor) {
                    selectedSlot = i
                    subsystem.robot.telemetry.addData("Auto: Found motif match", "Slot $i", TelemetryGroups.SPICERACK)
                    break
                }
            }
        }

        // If no motif match, fall back to any non-empty slot
        if (selectedSlot == -1) {
            for (i in 0..2) {
                if (SpiceRack.slotColors[i] != BallColor.Empty) {
                    selectedSlot = i
                    subsystem.robot.telemetry.addData("Auto: Using fallback slot", i, TelemetryGroups.SPICERACK)
                    break
                }
            }
        }

        // Position the selected slot for shooting
        if (selectedSlot != -1) {
            // Calculate correct shooting position using same formula as PrepareArtifactColorForShooter
            val targetRot = subsystem.getWrappedRot((selectedSlot * 2 - 3).toDouble())

            // Only move if we're not already at this position
            val currentWrapped = subsystem.getWrappedRot(subsystem.currentRot)
            if ((currentWrapped - targetRot).absoluteValue > 0.3) {
                subsystem.robot.telemetry.addData("Auto: Positioning slot for shoot", selectedSlot, TelemetryGroups.SPICERACK)
                subsystem.robot.telemetry.addData("Auto: Shoot target rot", targetRot, TelemetryGroups.SPICERACK)
                subsystem.targetRot = targetRot.roundToInt()
            } else {
                subsystem.robot.telemetry.addData("Auto: Already at shooting position", selectedSlot, TelemetryGroups.SPICERACK)
            }
        } else {
            subsystem.robot.telemetry.addData("Auto: No balls to shoot", true, TelemetryGroups.SPICERACK)
        }
    }
}