package org.firstinspires.ftc.teamcode.simulator

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.*
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem
import org.firstinspires.ftc.teamcode.Subsytem.ShooterLqrTuning
import org.firstinspires.ftc.teamcode.teleop.BioBuzzTeleOp
import org.mockito.Mockito.*
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.URLDecoder
import java.nio.charset.StandardCharsets
import java.util.concurrent.CompletableFuture
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.exp

object JvmTeleopBridge {
    @JvmStatic
    fun main(args: Array<String>) {
        if (args.contains("--worker")) runWorker() else serveHttp()
    }

    fun serveHttp() {
        val workers = ConcurrentHashMap<Int, WorkerProcess>()
        val clients = Executors.newCachedThreadPool()
        val socket = ServerSocket(8765, 16, InetAddress.getByName("127.0.0.1"))
        Runtime.getRuntime().addShutdownHook(Thread {
            runCatching { socket.close() }
            workers.values.forEach(WorkerProcess::close)
            clients.shutdownNow()
        })
        println("BioBuzz JVM TeleOp bridge listening on http://127.0.0.1:8765")
        try {
            while (!socket.isClosed) {
                val client = socket.accept()
                clients.execute {
                    try {
                        handle(client, workers)
                    } catch (failure: Exception) {
                        System.err.println("TeleOp bridge request failed: ${failure.message}")
                        client.close()
                    }
                }
            }
        } catch (failure: IOException) {
            if (!socket.isClosed) throw failure
        } finally {
            socket.close()
            clients.shutdownNow()
            workers.values.forEach(WorkerProcess::close)
        }
    }

    private fun handle(socket: Socket, workers: ConcurrentHashMap<Int, WorkerProcess>) {
        socket.use { client ->
            val input = BufferedInputStream(client.getInputStream())
            val request = readHttpLine(input)?.split(' ') ?: return
            val method = request.getOrNull(0).orEmpty()
            val target = request.getOrNull(1).orEmpty()
            val path = target.substringBefore('?')
            val query = target.substringAfter('?', "")
            val headers = mutableMapOf<String, String>()
            while (true) {
                val line = readHttpLine(input) ?: break
                if (line.isEmpty()) break
                val colon = line.indexOf(':')
                if (colon > 0) headers[line.substring(0, colon).trim().lowercase()] = line.substring(colon + 1).trim()
            }
            if (method == "OPTIONS") {
                reply(client, 204, "")
                return
            }
            if (method == "GET" && path == "/health") {
                reply(client, 200, """{"ready":true}""")
                return
            }
            if (method != "POST" || path != "/tick") {
                reply(client, 404, """{"error":"Not found"}""")
                return
            }
            val robot = query.split('&').firstOrNull { it.startsWith("robot=") }
                ?.substringAfter('=')?.toIntOrNull()
            if (robot == null || robot !in 0..1) {
                reply(client, 400, """{"error":"robot must be 0 or 1"}""")
                return
            }
            val contentLength = headers["content-length"]?.toIntOrNull()?.coerceIn(0, 4096) ?: 0
            val bytes = ByteArray(contentLength)
            var read = 0
            while (read < bytes.size) {
                val count = input.read(bytes, read, bytes.size - read)
                if (count < 0) error("Incomplete request body")
                read += count
            }
            val payload = String(bytes, StandardCharsets.UTF_8)
            val worker = workers.computeIfAbsent(robot) { WorkerProcess() }
            try {
                val result = worker.exchange(payload)
                reply(client, if (result.startsWith("""{"error":""")) 503 else 200, result)
            } catch (failure: Exception) {
                reply(client, 503, """{"error":"${failure.message.orEmpty().jsonEscape()}"}""")
            }
        }
    }

    private fun readHttpLine(input: BufferedInputStream): String? {
        val bytes = ByteArrayOutputStream()
        var previous = -1
        while (true) {
            val current = input.read()
            if (current < 0) return if (bytes.size() == 0) null else String(bytes.toByteArray(), StandardCharsets.UTF_8)
            if (previous == '\r'.code && current == '\n'.code) return String(bytes.toByteArray(), StandardCharsets.UTF_8)
            if (previous >= 0) bytes.write(previous)
            previous = current
        }
    }

    private fun reply(socket: Socket, status: Int, body: String) {
        val bodyBytes = body.toByteArray(StandardCharsets.UTF_8)
        val reason = when (status) { 200 -> "OK"; 204 -> "No Content"; 400 -> "Bad Request"; 404 -> "Not Found"; else -> "Service Unavailable" }
        val header = "HTTP/1.1 $status $reason\r\n" +
            "Access-Control-Allow-Origin: *\r\n" +
            "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n" +
            "Access-Control-Allow-Headers: Content-Type\r\n" +
            "Content-Type: application/json; charset=utf-8\r\n" +
            "Content-Length: ${bodyBytes.size}\r\nConnection: close\r\n\r\n"
        socket.getOutputStream().apply {
            write(header.toByteArray(StandardCharsets.UTF_8))
            write(bodyBytes)
            flush()
        }
    }

    private class WorkerProcess {
        private val process = ProcessBuilder(
            File(System.getProperty("java.home"), "bin/${if (File.separatorChar == '\\') "java.exe" else "java"}").path,
            "-cp", System.getProperty("java.class.path"),
            JvmTeleopBridge::class.java.name, "--worker"
        ).redirectError(ProcessBuilder.Redirect.INHERIT).start()
        private val input = process.outputStream.bufferedWriter(StandardCharsets.UTF_8)
        private val output = process.inputStream.bufferedReader(StandardCharsets.UTF_8)

        init {
            check(output.readLine() == "READY") { "TeleOp worker failed to start" }
        }

        @Synchronized fun exchange(payload: String): String {
            input.write(payload)
            input.newLine()
            input.flush()
            return output.readLine() ?: error("TeleOp worker exited with code ${process.waitFor()}")
        }

        fun close() {
            process.destroy()
            if (!process.waitFor(2, TimeUnit.SECONDS)) process.destroyForcibly()
        }
    }

    private fun runWorker() {
        val runtime = OpModeRuntime()
        runtime.start()
        println("READY")
        System.out.flush()
        generateSequence { readLine() }.forEach { payload ->
            try {
                println(runtime.tick(parseForm(payload)).get(10, TimeUnit.SECONDS))
            } catch (failure: Exception) {
                System.err.println("TeleOp frame failed: ${failure.message}")
                println("""{"error":"${failure.message.orEmpty().jsonEscape()}"}""")
            }
            System.out.flush()
        }
    }

    private data class Frame(
        val axes: List<Double>,
        val buttons: List<Double>,
        val x: Double,
        val z: Double,
        val heading: Double,
        val dt: Double
    )

    private fun parseForm(text: String): Frame {
        val fields = text.split('&').associate { entry ->
            val parts = entry.split('=', limit = 2)
            URLDecoder.decode(parts[0], StandardCharsets.UTF_8) to
                URLDecoder.decode(parts.getOrElse(1) { "" }, StandardCharsets.UTF_8)
        }
        fun number(key: String, default: Double = 0.0) =
            fields[key]?.toDoubleOrNull()?.takeIf(Double::isFinite) ?: default
        fun values(key: String) = fields[key].orEmpty().split(',')
            .mapNotNull { it.toDoubleOrNull()?.takeIf(Double::isFinite) }
        return Frame(values("axes"), values("buttons"), number("x"), number("z"),
            number("heading"), number("dt", 1.0 / 60.0).coerceIn(0.0, 0.1))
    }

    private fun String.jsonEscape() = replace("\\", "\\\\").replace("\"", "\\\"")

    private class OpModeRuntime {
        private val frames = LinkedBlockingQueue<Pair<Frame, CompletableFuture<String>>>()
        private val current = AtomicReference<Pair<Frame, CompletableFuture<String>>?>()
        private val pose = AtomicReference(MotionState.zero())
        private val hardware = FakeHardware()
        private val teleop = mock(
            BioBuzzTeleOp::class.java,
            withSettings().useConstructor(object : BioBuzzTeleOp.TeleOpRuntime {
                override fun panelsTelemetry(): Telemetry = mock(Telemetry::class.java)
                override fun localizer(hardwareMap: HardwareMap): Localizer = object : Localizer {
                    override fun state(): MotionState = pose.get()
                    override fun update() = Unit
                    override fun setPose(pose: Pose) = Unit
                    override fun reset() = Unit
                }

                override fun holdPositionWhileShooting() = false

                override fun outputsCommitted() {
                    current.getAndSet(null)?.second?.complete(hardware.output())
                }
            }).defaultAnswer(CALLS_REAL_METHODS)
        )

        fun start() {
            teleop.hardwareMap = hardware.map
            teleop.telemetry = mock(Telemetry::class.java)
            teleop.gamepad1 = Gamepad()
            teleop.gamepad2 = Gamepad()
            doReturn(false).`when`(teleop).opModeInInit()
            doReturn(false).`when`(teleop).isStopRequested
            doAnswer {
                val next = frames.take()
                hardware.advance(next.first.dt)
                pose.set(next.first.toMotionState())
                next.first.applyTo(teleop.gamepad1)
                current.set(next)
                true
            }.`when`(teleop).opModeIsActive()
            Thread({ teleop.runOpMode() }, "BioBuzz simulator OpMode").apply {
                isDaemon = true
                start()
            }
        }

        fun tick(frame: Frame): CompletableFuture<String> {
            val future = CompletableFuture<String>()
            frames.put(frame to future)
            return future
        }
    }

    private class FakeHardware {
        private data class MotorState(
            @Volatile var power: Double = 0.0,
            @Volatile var ticksPerSecond: Double = 0.0
        )

        private val states = linkedMapOf<String, MotorState>()
        private val blocker = mock(Servo::class.java)
        private val blockerPosition = AtomicReference(0.78)
        val map = mock(HardwareMap::class.java)

        init {
            for (name in listOf("driveFL", "driveFR", "driveBL", "driveBR", "shooter1", "shooter2", "intake1", "intake2")) {
                val state = MotorState()
                val motor = mock(DcMotorEx::class.java)
                val controller = mock(DcMotorController::class.java)
                val type = mock(MotorConfigurationType::class.java)
                `when`(type.ticksPerRev).thenReturn(28.0)
                `when`(motor.motorType).thenReturn(type)
                `when`(controller.connectionInfo).thenReturn("Simulator hub")
                `when`(motor.controller).thenReturn(controller)
                `when`(motor.power).thenAnswer { state.power }
                `when`(motor.velocity).thenAnswer { state.ticksPerSecond }
                doAnswer { state.power = it.getArgument(0); null }.`when`(motor).power = anyDouble()
                doAnswer { state.ticksPerSecond = it.getArgument(0); null }.`when`(motor).setVelocity(anyDouble())
                `when`(map.get(DcMotor::class.java, name)).thenReturn(motor)
                `when`(map.get(DcMotorEx::class.java, name)).thenReturn(motor)
                states[name] = state
            }
            doAnswer { blockerPosition.set(it.getArgument(0)); null }.`when`(blocker).position = anyDouble()
            `when`(blocker.position).thenAnswer { blockerPosition.get() }
            `when`(map.get(Servo::class.java, "blocker")).thenReturn(blocker)
            val sensor = mock(VoltageSensor::class.java)
            `when`(sensor.voltage).thenReturn(12.0)
            `when`(map.getAll(VoltageSensor::class.java)).thenReturn(listOf(sensor))
            val hub = mock(LynxModule::class.java)
            `when`(hub.connectionInfo).thenReturn("Simulator hub")
            `when`(map.getAll(LynxModule::class.java)).thenReturn(listOf(hub))
        }

        fun advance(dt: Double) {
            val power = abs(states.getValue("shooter1").power)
            val targetRpm = power * 12.0 / ShooterLqrTuning.kV
            val previous = states.getValue("shooter1").ticksPerSecond * 60.0 / 28.0
            val nextRpm = previous + (targetRpm - previous) * (1.0 - exp(-dt / 0.55))
            val speed = nextRpm * 28.0 / 60.0
            states.getValue("shooter1").ticksPerSecond = speed
            states.getValue("shooter2").ticksPerSecond = speed
        }

        fun output(): String {
            val fl = states.getValue("driveFL").power
            val fr = states.getValue("driveFR").power
            val bl = states.getValue("driveBL").power
            val br = states.getValue("driveBR").power
            val scale = 4.0
            val forward = (fl + fr + bl + br) / scale
            val strafe = (fl - fr - bl + br) / scale
            val turn = (fl - fr + bl - br) / scale
            val intake = states.getValue("intake1").power.coerceAtLeast(0.0)
            val shooting = states.getValue("shooter1").power > 0.01 && blockerPosition.get() < 0.7
            return """{"forward":$forward,"strafeRight":$strafe,"turnRight":$turn,"intakePower":$intake,"shooting":$shooting}"""
        }
    }

    private fun Frame.toMotionState(): MotionState {
        val inchesPerMeter = 39.37007874015748
        return MotionState.ofVelocity(
            Pose(x * inchesPerMeter, z * inchesPerMeter, heading),
            Velocity.zero()
        )
    }

    private fun Frame.applyTo(gamepad: Gamepad) {
        fun axis(index: Int) = axes.getOrElse(index) { 0.0 }.toFloat().coerceIn(-1f, 1f)
        fun button(index: Int) = buttons.getOrElse(index) { 0.0 } > 0.4
        gamepad.left_stick_x = axis(0)
        gamepad.left_stick_y = axis(1)
        gamepad.right_stick_x = axis(2)
        gamepad.a = button(0)
        gamepad.b = button(1)
        gamepad.x = button(2)
        gamepad.y = button(3)
        gamepad.left_bumper = button(4)
        gamepad.right_bumper = button(5)
        gamepad.left_trigger = buttons.getOrElse(6) { 0.0 }.toFloat()
        gamepad.right_trigger = buttons.getOrElse(7) { 0.0 }.toFloat()
        gamepad.left_stick_button = button(10)
        gamepad.right_stick_button = button(11)
        gamepad.dpad_up = button(12)
        gamepad.dpad_down = button(13)
        gamepad.dpad_left = button(14)
        gamepad.dpad_right = button(15)
    }
}
