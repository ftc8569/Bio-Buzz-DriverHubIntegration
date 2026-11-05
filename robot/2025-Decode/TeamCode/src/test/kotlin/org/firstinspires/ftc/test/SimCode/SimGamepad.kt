package org.firstinspires.ftc.test.SimCode

import org.firstinspires.ftc.teamcode.io.ButtonType
import org.firstinspires.ftc.teamcode.io.GamepadIO
import org.firstinspires.ftc.teamcode.io.Input
import org.firstinspires.ftc.teamcode.io.TriggerType
import org.lwjgl.glfw.GLFW
import org.lwjgl.glfw.GLFWGamepadState

class SimGamepad: GamepadIO() {

    var jid: Int = 0;

    init {
        check(GLFW.glfwInit()) { "Unable to initialize GLFW" }

        for (jid in GLFW.GLFW_JOYSTICK_1..GLFW.GLFW_JOYSTICK_LAST) {
            if (GLFW.glfwJoystickPresent(jid)) {
                println("Joystick connected: " + GLFW.glfwGetJoystickName(jid))
                this.jid = jid;
                break;
            }
        }
    }

    private fun isControllerConnected(): Boolean {
        return GLFW.glfwJoystickPresent(jid)
    }
//
//
    fun buttonToButtonValue(button: ButtonType): Boolean {
        return GLFW.glfwGetJoystickButtons(jid)!!.get(
            when (button) {
                ButtonType.A -> 0
                ButtonType.B -> 1
                ButtonType.X -> 2
                ButtonType.Y -> 3
                ButtonType.DPadUp -> 11
                ButtonType.DPadRight -> 12
                ButtonType.DPadDown -> 13
                ButtonType.DPadLeft -> 14
                ButtonType.Back -> 6
                ButtonType.Start -> 7
                ButtonType.Guide -> 10
                ButtonType.LeftBumper -> 4
                ButtonType.RightBumper -> 5
                ButtonType.LeftStick -> 8
                ButtonType.RightStick -> 9
            }
        ).toInt() == 1
    }

    fun inputToInputValue(input: Input): Double {
        return GLFW.glfwGetJoystickAxes(jid)!!.get(
            when (input) {
                Input.LeftTrigger -> 2
                Input.RightTrigger -> 5
                Input.LeftStickX -> 0
                Input.LeftStickY -> 1
                Input.RightStickX -> 3
                Input.RightStickY -> 4
            }
        ).toDouble()
    }

    override fun tick() {
        // don't try to access the controller if it isn't connected
        if (!isControllerConnected()) {
            return;
        }

        // update double types
        inputValuesMap.set(Input.LeftTrigger, inputToInputValue(Input.LeftTrigger))
        inputValuesMap.set(Input.RightTrigger, inputToInputValue(Input.RightTrigger))
        inputValuesMap.set(Input.LeftStickX, inputToInputValue(Input.LeftStickX))
        inputValuesMap.set(Input.LeftStickY, inputToInputValue(Input.LeftStickY))
        inputValuesMap.set(Input.RightStickX, inputToInputValue(Input.RightStickX))
        inputValuesMap.set(Input.RightStickY, inputToInputValue(Input.RightStickY))

        // handle button stuff
        for (buttonType in buttonValuesMap.keys) {
            buttonValuesMap.get(buttonType)!!.isPressed = buttonToButtonValue(buttonType)
        }
    }

}