package org.firstinspires.ftc.teamcode.autonomous

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.io.HardwareIO

@Autonomous(name = "MoveForwardAuto", group = "Competition")
class MoveForwardAuto: LinearOpMode() {
    override fun runOpMode() {
        val hardware = HardwareIO(hardwareMap, false)

//        while (opModeInInit()) robot.initUpdate()

        waitForStart()
        if (isStopRequested) {
            return
        }

        hardware.frontLeft = 0.5
        hardware.frontRight = 0.5
        hardware.backLeft = 0.5
        hardware.backRight = 0.5

        hardware.tick()

        sleep(600)

        hardware.frontLeft = 0.0
        hardware.frontRight = 0.0
        hardware.backLeft = 0.0
        hardware.backRight = 0.0

        hardware.tick()

        while (!isStopRequested) {}
    }

}