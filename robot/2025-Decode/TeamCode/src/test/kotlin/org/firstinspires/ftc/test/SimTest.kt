package org.firstinspires.ftc.test.SimTest

import org.firstinspires.ftc.teamcode.common.OpModeType
import org.firstinspires.ftc.teamcode.common.Robot
import org.firstinspires.ftc.teamcode.common.subsystems.Drivetrain
import org.firstinspires.ftc.teamcode.io.DummyGamepad
import org.firstinspires.ftc.test.RerunLogging
import org.firstinspires.ftc.test.SimCode.SimGamepad
import org.firstinspires.ftc.test.SimCode.SimIO
import org.firstinspires.ftc.test.SimCode.SimTelemetry
import org.junit.Test
import org.junit.runner.RunWith
import org.junit.runners.JUnit4

@RunWith(JUnit4::class)
class SimTest {
    @Test
    fun testRun() {
        val simIo = SimIO()
        val robot = Robot(
            simIo,
            DummyGamepad(),
            SimGamepad(),
            SimTelemetry(),
            OpModeType.TELEOP
        );

        RerunLogging.connect("sim", "rerun+http://127.0.0.1:9876/proxy").use {

            while (true) {
                robot.run()

                it.logState(robot, simIo.field, simIo.mecanumSim.body.position.get2(), simIo)
            }

        }
    }
}