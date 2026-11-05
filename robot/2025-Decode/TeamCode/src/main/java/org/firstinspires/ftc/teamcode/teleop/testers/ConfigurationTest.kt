package org.firstinspires.ftc.teamcode.teleop.testers

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx

@TeleOp(name = "ConfigurationTest", group = "Tests")
class ConfigurationTest: LinearOpMode() {

    override fun runOpMode() {
        val frontRight: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveFrontRight")
        val frontLeft: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveFrontLeft")
        val backRight: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveBackRight")
        val backLeft: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "driveBackLeft")

        waitForStart()
        if (isStopRequested) return

        while(opModeIsActive()) {
            if(gamepad1.left_trigger > 0.5) frontLeft.power = 0.5
            else frontLeft.power = 0.0

            if(gamepad1.left_bumper) backLeft.power = 0.5
            else backLeft.power = 0.0

            if(gamepad1.right_trigger > 0.5) frontRight.power = 0.5
            else frontRight.power = 0.0

            if(gamepad1.right_bumper) backRight.power = 0.5
            else backRight.power = 0.0

            telemetry.addData("FrontLeft Power", frontLeft.power)
            telemetry.addData("BackLeft Power", backLeft.power)
            telemetry.addData("FrontRight Power", frontRight.power)
            telemetry.addData("BackRight Power", backRight.power)

            telemetry.update()
        }
    }

}