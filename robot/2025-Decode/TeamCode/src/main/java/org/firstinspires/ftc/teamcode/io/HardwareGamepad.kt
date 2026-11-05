package org.firstinspires.ftc.teamcode.io

import com.qualcomm.robotcore.hardware.Gamepad

class HardwareGamepad(hardwareGamepad: Gamepad): GamepadIO() {

    val gamepad = hardwareGamepad

    fun buttonToButtonValue(button: ButtonType): Boolean {
        return when (button) {
            ButtonType.A -> gamepad.a
            ButtonType.B -> gamepad.b
            ButtonType.X -> gamepad.x
            ButtonType.Y -> gamepad.y
            ButtonType.DPadUp -> gamepad.dpad_up
            ButtonType.DPadRight -> gamepad.dpad_right
            ButtonType.DPadDown -> gamepad.dpad_down
            ButtonType.DPadLeft -> gamepad.dpad_left
            ButtonType.Back -> gamepad.back
            ButtonType.Start -> gamepad.start
            ButtonType.Guide -> gamepad.guide
            ButtonType.LeftBumper -> gamepad.left_bumper
            ButtonType.RightBumper -> gamepad.right_bumper
            ButtonType.LeftStick -> gamepad.left_stick_button
            ButtonType.RightStick -> gamepad.right_stick_button
        }
    }

    override fun tick() {
        // update double types
        inputValuesMap.set(Input.LeftTrigger, gamepad.left_trigger.toDouble())
        inputValuesMap.set(Input.RightTrigger, gamepad.right_trigger.toDouble())
        inputValuesMap.set(Input.LeftStickX, gamepad.left_stick_x.toDouble())
        inputValuesMap.set(Input.LeftStickY, gamepad.left_stick_y.toDouble())
        inputValuesMap.set(Input.RightStickX, gamepad.right_stick_x.toDouble())
        inputValuesMap.set(Input.RightStickY, gamepad.right_stick_y.toDouble())

        for (buttonType in buttonValuesMap.keys) {
            buttonValuesMap.get(buttonType)!!.isPressed = buttonToButtonValue(buttonType)
        }
    }

}