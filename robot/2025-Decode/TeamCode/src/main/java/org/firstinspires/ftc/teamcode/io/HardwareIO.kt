package org.firstinspires.ftc.teamcode.io

import com.qualcomm.hardware.limelightvision.LLResultTypes
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.rev.RevColorSensorV3
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit
import org.firstinspires.ftc.teamcode.common.Constants
import org.firstinspires.ftc.teamcode.common.Constants.IntakeConstants
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Brake.BrakeConstants
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight
import org.firstinspires.ftc.teamcode.io.handlers.LimelightIO
import org.firstinspires.ftc.teamcode.utils.NormalizedRGBA


/***
 * This class is going to be used to abstract all robot IO, although right now
 * it only abstracts input sensors to speed them up.
 */
class HardwareIO(hardwareMap: HardwareMap, private val isAuto: Boolean) : RobotIO {

    // Drivetrain motors
    private val frontRightMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveFrontRight")
    private val frontLeftMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveFrontLeft")
    private val backRightMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveBackRight")
    private val backLeftMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveBackLeft")

    // odometry stuff
    private val pinpoint: GoBildaPinpointDriver?
    @Volatile
    private var lastPinpointPose = Pose2D(
        DistanceUnit.METER,
        0.0,
        0.0,
        AngleUnit.RADIANS,
        0.0)
    @Volatile
    private var lastPinpointVel = Pose2D(
        DistanceUnit.METER,
        0.0,
        0.0,
        AngleUnit.RADIANS,
        0.0)

    private val intakeMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "intake")

    private val turntableServo1: CRServo = hardwareMap.get(CRServo::class.java, "turntable1")
    private val turntableServo2: CRServo = hardwareMap.get(CRServo::class.java, "turntable2")

    private val shooterMainMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "shooter")
    private val transferMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "transfer")
    private val shooterServo: Servo = hardwareMap.get(Servo::class.java, "shooterServo")
    private val brakeServoFront: Servo = hardwareMap.get(Servo::class.java, "brakeFront")
    private val brakeServoBack: Servo = hardwareMap.get(Servo::class.java, "brakeBack")

    private val spiceRackMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "spiceRack")
    private val spiceRackColorSensor: RevColorSensorV3 = hardwareMap.get(RevColorSensorV3::class.java, "RevColorSensorV3")

    private val limelight: Limelight3A = hardwareMap.get(Limelight3A::class.java, "limelight")

    private val voltageSensor = hardwareMap.get(VoltageSensor::class.java, "Control Hub")

    private val limelightIO = LimelightIO(limelight)
//    private val globalShutterVisionPortal: VisionPortal
//    val globalShutteProcessor: GlobalShutterProcessor

    override var frontRight: Double = 0.0
    override var frontLeft: Double = 0.0
    override var backRight: Double = 0.0
    override var backLeft: Double = 0.0
    override var turntable: Double = 0.0
    override var intake: Double = 0.0
    override var shooterMain: Double = 0.0
    override var transfer: Double = 0.0
    override var hood: Double = Constants.ShooterConstants.hoodFullUp
    override var spiceRack: Double = 0.0
    override var brakeFront: Double = BrakeConstants.BRAKE_CLOSED
    override var brakeBack: Double = BrakeConstants.BRAKE_CLOSED + BrakeConstants.BACK_BRAKE_OFFSET

    private val allHubs = hardwareMap.getAll(LynxModule::class.java)

    private val startTime = System.nanoTime()
    private var lastLoop: Long = startTime

    override fun resetTimer() {
        lastLoop = System.nanoTime()
    }

    override fun currentTime(): Double {
        return (System.nanoTime() - startTime) / 1.0e9
    }

    override fun timeStep(time: Double): Double {
        val timeOffset = (lastLoop/1.0e9 + time) - currentTime()

        if (timeOffset > 0.0) {
            Thread.sleep((timeOffset * 1000).toLong())
        }

        val endingTime = System.nanoTime()
        val dt = (endingTime - lastLoop) / 1.0e9
        lastLoop = endingTime
        return dt
    }

    init {
        limelightIO.init()
        limelightIO.startPolling()
//        globalShutteProcessor = GlobalShutterProcessor()
//        globalShutterVisionPortal = VisionPortal.Builder()
//            .setCamera(hardwareMap.get(WebcamName::class.java, "GlobalShutter"))
//            .addProcessor(globalShutteProcessor)
//            .build()

        // Drive Train
        frontRightMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        backRightMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

        backLeftMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        backLeftMotor.direction = DcMotorSimple.Direction.REVERSE

        frontLeftMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        frontLeftMotor.direction = DcMotorSimple.Direction.REVERSE
        // End Drive Train

        // start shooters
        shooterMainMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        shooterMainMotor.direction = DcMotorSimple.Direction.REVERSE
//        shooterMain.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
        // End shooters

        intakeMotor.direction = DcMotorSimple.Direction.REVERSE

        transferMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        transferMotor.direction = DcMotorSimple.Direction.REVERSE

        // This was for when our turntable used a motor
//        turntableMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
//        turntableMotor.direction = DcMotorSimple.Direction.REVERSE
//        if (isAuto || !Robot.isComingFromAuto) {
//            turntableMotor.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
//        }
//        turntableMotor.mode = DcMotor.RunMode.RUN_USING_ENCODER

        if (isAuto || !Robot.isComingFromAuto) {
            spiceRackMotor.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
            transferMotor.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
            transferMotor.mode = DcMotor.RunMode.RUN_USING_ENCODER
        }
        spiceRackMotor.mode = DcMotor.RunMode.RUN_USING_ENCODER
        spiceRackMotor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

        if (!isAuto) {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver::class.java, "pinpoint")
            pinpoint.setOffsets(Constants.xPodOffset, Constants.yPodOffset, DistanceUnit.MM)
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED)

            if (Robot.isComingFromAuto) {
                // Read the Pinpoint's persisted pose from auto before reconfiguring
                pinpoint.update()
                lastPinpointPose = Pose2D(
                    DistanceUnit.METER,
                    pinpoint.getPosX(DistanceUnit.METER),
                    pinpoint.getPosY(DistanceUnit.METER),
                    AngleUnit.RADIANS,
                    pinpoint.getHeading(AngleUnit.RADIANS))
            } else {
                pinpoint.setHeading(0.0, AngleUnit.RADIANS)
                recalibratePinpoint()
            }
        } else {
            pinpoint = null
        }

        // https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html
        for (hub in allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL)
        }
    }

    override fun limelightDetectedMotif(): Limelight.Motif? { return limelightIO.curMotif }
    override fun limelightLocalizationAprilTagCount(): Int { return limelightIO.localizationTags }
    override fun limelightLocalization(): Pose2D? { return limelightIO.localization }
    override fun limelightLatencyMs(): Double { return limelightIO.totalLatencyMs }
    override fun yoinkCurrentLimelightTags(): MutableList<LLResultTypes.FiducialResult>? {
        val tags = limelightIO.curTags
        return tags
    }
    override fun setLimelightYaw(yaw: Double) {
        limelightIO.updateYaw(yaw)
    }
    override fun limelightGivenYaw(): Double { return limelightIO.currentYaw.get() }

    @Volatile private var lastSpiceRackPos: Int = 0
    override fun spiceRackPos(): Int {
        return lastSpiceRackPos
    }

    @Volatile
    private var spiceRackNormalizedColors: NormalizedRGBA = NormalizedRGBA();
    override fun colorSensorRGBA(): NormalizedRGBA {
        return spiceRackNormalizedColors
    }

    override fun initPinpoint() {
        pinpoint?.resetPosAndIMU()
    }

    override fun setPinpointPos(pose: Pose2D) {
        if(pinpoint == null) return
        // this is not a bug, pinpoint uses the axes opposite of what we use
        pinpoint.setPosX(pose.getX(DistanceUnit.METER), DistanceUnit.METER)
        pinpoint.setPosY(pose.getY(DistanceUnit.METER), DistanceUnit.METER)
        pinpoint.setHeading(pose.getHeading(AngleUnit.RADIANS), AngleUnit.RADIANS)
        lastPinpointPose = Pose2D(
            DistanceUnit.METER,
            pose.getX(DistanceUnit.METER),
            pose.getY(DistanceUnit.METER),
            AngleUnit.RADIANS,
            pose.getHeading(AngleUnit.RADIANS))
    }

    override fun pinpointGetPose(): Pose2D {
        // this is not a bug, pinpoint uses the axes opposite of what we use
        return lastPinpointPose
    }

    override fun pinpointGetVel(): Pose2D {
        // this is not a bug, pinpoint uses the axes opposite of what we use
        return lastPinpointVel
    }

    override fun recalibratePinpoint() {
        pinpoint?.recalibrateIMU()
    }

    @Volatile private var lastIntakeRPM: Double = 0.0
    override fun intakeRPM(): Double { return lastIntakeRPM }

    @Volatile private var lastTurntablePos: Int = 0
    override fun turntablePos(): Int { return -lastTurntablePos }

    @Volatile private var lastShooterRPM: Double = 0.0
    override fun shooterRPM(): Double { return lastShooterRPM }

    @Volatile private var readThreadRunning = false
    private var readThread: Thread? = null

    override fun startIO() {
        readThreadRunning = true
        readThread = Thread {
            while (readThreadRunning && !Thread.currentThread().isInterrupted) {
                try {
                    for (hub in allHubs) hub.clearBulkCache()
                    lastTurntablePos = transferMotor.currentPosition
                    lastIntakeRPM = intakeMotor.velocity * 60.0 / IntakeConstants.ticksPerRot
                    lastShooterRPM =
                        shooterMainMotor.velocity * 60.0 / Constants.ShooterConstants.ticksPerRot
                    lastSpiceRackPos = spiceRackMotor.currentPosition

                    hubVoltage = voltageSensor.voltage

                    val colors = spiceRackColorSensor.normalizedColors
                    spiceRackNormalizedColors = NormalizedRGBA(
                        colors.red,
                        colors.green,
                        colors.blue,
                        colors.alpha
                    )

                    if (!isAuto && pinpoint != null) {
                        pinpoint.update()
                        lastPinpointPose = Pose2D(
                            DistanceUnit.METER,
                            pinpoint.getPosX(DistanceUnit.METER),
                            pinpoint.getPosY(DistanceUnit.METER),
                            AngleUnit.RADIANS,
                            pinpoint.getHeading(AngleUnit.RADIANS))
                        lastPinpointVel = Pose2D(
                            DistanceUnit.METER,
                            pinpoint.getVelX(DistanceUnit.METER),
                            pinpoint.getVelY(DistanceUnit.METER),
                            AngleUnit.RADIANS,
                            pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)
                        )
                    }
                } catch (e: InterruptedException) {
                    break
                } catch (e: Exception) {
                    continue
                }
            }
        }.apply {
            name = "HardwareIO-ReadThread"
            start()
        }
    }

    @Volatile
    private var hubVoltage = voltageSensor.voltage
    override fun getHubVoltage(): Double {
        return hubVoltage
    }


    /**
     * Input caching! Motor and servo writes are cached here so that we only send
     * the writes that are required. This will help speed things up even more!
     */

    private val cache = java.util.concurrent.ConcurrentHashMap<String, Double>()

    private fun writeMotorOnChange(name: String, value: Double, motor: DcMotorEx) {
        if(cache[name] != value) {
            cache[name] = value
            motor.power = value
        }
    }

    private fun writeServoPositionOnChange(name: String, value: Double, servo: Servo) {
        if(cache[name] != value) {
            cache[name] = value
            servo.position = value
        }
    }

    private fun writeServoPowerOnChange(name: String, value: Double, servo: CRServo) {
        if(cache[name] != value) {
            cache[name] = value
            servo.power = value
        }
    }

    override fun tick() {
        // -- Writes --

        // Drivetrain Motors
        if (!isAuto) {
            writeMotorOnChange("frontRight", frontRight, frontRightMotor)
            writeMotorOnChange("frontLeft", frontLeft, frontLeftMotor)
            writeMotorOnChange("backRight", backRight, backRightMotor)
            writeMotorOnChange("backLeft", backLeft, backLeftMotor)
        }

        // Subsystem Motors
        writeMotorOnChange("intake", intake, intakeMotor)
        writeMotorOnChange("shooterMain", shooterMain, shooterMainMotor)
        writeMotorOnChange("spiceRack", spiceRack, spiceRackMotor)
        writeMotorOnChange("transfer", transfer, transferMotor)

        // Servos
        writeServoPositionOnChange("brakeFront", brakeFront, brakeServoFront)
        writeServoPositionOnChange("brakeBack", brakeBack, brakeServoBack)
        writeServoPositionOnChange("shooterServo", hood, shooterServo)

        // Continuous Rotation Servo
        writeServoPowerOnChange("turntable1", turntable, turntableServo1)
        writeServoPowerOnChange("turntable2", turntable, turntableServo2)
    }

    override fun stopIO() {
//        globalShutterVisionPortal.close()
        readThreadRunning = false
        readThread?.let { thread ->
            thread.interrupt()
            try {
                thread.join(1000)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
        readThread = null
        limelightIO.stopPolling()
    }


}