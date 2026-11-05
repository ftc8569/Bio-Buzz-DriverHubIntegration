package org.firstinspires.ftc.test.SimCode

import com.arcrobotics.ftclib.geometry.Vector2d
import kotlinx.coroutines.withTimeoutOrNull
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.io.RobotIO
import org.firstinspires.ftc.teamcode.utils.NormalizedRGBA
import org.firstinspires.ftc.test.SimCode.Drivetrain.Mecanum
import org.firstinspires.ftc.test.SimCode.Drivetrain.MecanumParams
import org.firstinspires.ftc.test.SimCode.Intake.IntakeParams
import org.firstinspires.ftc.test.SimCode.Intake.SimIntake
import org.firstinspires.ftc.test.SimCode.field.ArtifactColor
import org.firstinspires.ftc.test.SimCode.field.ArtifactParams
import org.firstinspires.ftc.test.SimCode.field.Field
import org.firstinspires.ftc.test.SimCode.field.SimArtifact

class SimIO: RobotIO {
    val physicsSim = PhysicsSim()

    val imuSim = IMU()
    val mecanumSim = Mecanum(this,
        MecanumParams(
            20.0,
            0.415,
            0.43,
            0.38,
            0.052,
            Vector2d(0.285, 0.335),
            1.83,
            9.2,
            435.0
        )
    )

    val intakeSim = SimIntake(
        this,
        IntakeParams(
            1.83,
            9.2,
            435.0,
            0.002,
            0.02
        )
    )


    val field = Field(
        this,
        mutableListOf(
            // Right field artifacts
            SimArtifact(
                Vector2d(1.219 - 0.125, 0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219, 0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219 + 0.125, 0.30475),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219 - 0.125, -0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219, -0.30475),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219 + 0.125, -0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219 - 0.125, -0.91425),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219, -0.91425),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(1.219 + 0.125, -0.91425),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),

            // Left field artifacts
            SimArtifact(
                Vector2d(-1.219 + 0.125, 0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219, 0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219 - 0.125, 0.30475),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219 + 0.125, -0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219, -0.30475),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219 - 0.125, -0.30475),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219 + 0.125, -0.91425),
                ArtifactColor.Green,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219, -0.91425),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
            SimArtifact(
                Vector2d(-1.219 - 0.125, -0.91425),
                ArtifactColor.Purple,
                this,
                ArtifactParams()
            ),
        )
    )

    override var frontRight: Double = 0.0
    override var frontLeft: Double = 0.0
    override var backRight: Double = 0.0
    override var backLeft: Double = 0.0

    // TODO: simulate these functions
    override fun initPinpoint() {}
    override fun setPinpointPos(pose: Pose2D) {}
    override fun pinpointGetPose(): Pose2D {
        return Pose2D(DistanceUnit.METER, mecanumSim.pos.x, mecanumSim.pos.y, AngleUnit.RADIANS, mecanumSim.heading)
    }

    override fun pinpointGetVel(): Pose2D {
        TODO("Not yet implemented")
    }

    override fun recalibratePinpoint() {
    }

    override var intake: Double = 0.0

    override fun intakeRPM(): Double {
        return intakeSim.getIntakeRPM()
    }

    override var shooterMain: Double = 0.0

    override fun shooterMotorRPM(): Double = 0.0

    override var spiceRack: Double = 0.0

    override fun spiceRackPos(): Int {
        return 0
    }

    override var turntable: Double = 0.0
    override fun turntablePos(): Int {
        return 0
    }

    override fun colorSensorRGBA(): NormalizedRGBA {
        return NormalizedRGBA()
    }

    override var brakeFront: Double
        get() = TODO("Not yet implemented")
        set(value) {}
    override var brakeBack: Double
        get() = TODO("Not yet implemented")
        set(value) {}

    override var transfer: Double = 0.0
    override var hood: Double
        get() = TODO("Not yet implemented")
        set(value) {}

    override fun limelightDetectedMotif(): Limelight.Motif {
        return Limelight.Motif.GPP
    }

    override fun limelightLocalizationAprilTagCount(): Int {
        return 0
    }

    override fun limelightLocalization(): Pose2D {
        return Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, 0.0);
    }

    override fun limelightLatencyMs(): Double = 0.0

    override fun yoinkCurrentLimelightTags(): MutableList<com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult>? = null

    override fun setLimelightYaw(yaw: Double) {}
    override fun limelightGivenYaw(): Double = 0.0

    override fun getHubVoltage(): Double = 12.0

    private val startTimeNanos = System.nanoTime()
    private var lastLoop: Double = 0.0

    override fun resetTimer() {
        lastLoop = currentTime()
    }

    var timeStepMultiplier: Double = 1.0;

    override fun currentTime(): Double {
        val offset = (System.nanoTime()-startTimeNanos) / 1.0e9
        if (timeStepMultiplier > 0) {
            return offset / timeStepMultiplier
        }
        return offset
    }

    override fun timeStep(time: Double): Double {
        if (timeStepMultiplier > 0) {
            val timeOffset =
                (lastLoop + (time)) - currentTime()

            if (timeOffset > 0.0) {
                Thread.sleep(((timeOffset * timeStepMultiplier) * 1000.0).toLong())
            }

            val endingTime = currentTime()
            val dt = (endingTime - lastLoop) / timeStepMultiplier
            lastLoop = endingTime
            return dt
        }

        return time
    }

    private var lastTickTime = System.nanoTime();
    override fun tick() {
        val dt = (System.nanoTime()-lastTickTime)/1.0e9;
        lastTickTime = System.nanoTime()

        // tick physics sim
        field.physicsTick();
        mecanumSim.physicsTick(frontRight, frontLeft, backRight, backLeft)

        // update physics sim
        physicsSim.tickPhysics(dt)

        // tick logic
        val angleOffset = mecanumSim.tick(dt)
        imuSim.tick(dt, angleOffset)
        intakeSim.tick(dt, intake)
        field.tick()
    }

}