package org.firstinspires.ftc.teamcode.io

import com.arcrobotics.ftclib.command.button.Button

enum class ButtonType {
    A,
    B,
    X,
    Y,
    DPadUp,
    DPadRight,
    DPadDown,
    DPadLeft,
    Back,
    Start,
    Guide,
    LeftBumper,
    RightBumper,
    LeftStick,
    RightStick
}

enum class Input {
    LeftTrigger,
    RightTrigger,
    LeftStickX,
    LeftStickY,
    RightStickX,
    RightStickY
}

enum class TriggerType {
    OnPress,
    OnRelease,
    WhilePressed,
    WhileReleased
}

abstract class GamepadIO {
    val inputValuesMap: HashMap<Input, Double> = hashMapOf(
        Input.LeftTrigger to 0.0,
        Input.RightTrigger to 0.0,
        Input.LeftStickX to 0.0,
        Input.LeftStickY to 0.0,
        Input.RightStickX to 0.0,
        Input.RightStickY to 0.0,
    )
    val buttonValuesMap: HashMap<ButtonType, GamepadButtonIO> = hashMapOf(
        ButtonType.A to GamepadButtonIO(),
        ButtonType.B to GamepadButtonIO(),
        ButtonType.X to GamepadButtonIO(),
        ButtonType.Y to GamepadButtonIO(),
        ButtonType.DPadUp to GamepadButtonIO(),
        ButtonType.DPadRight to GamepadButtonIO(),
        ButtonType.DPadDown to GamepadButtonIO(),
        ButtonType.DPadLeft to GamepadButtonIO(),
        ButtonType.Back to GamepadButtonIO(),
        ButtonType.Start to GamepadButtonIO(),
        ButtonType.Guide to GamepadButtonIO(),
        ButtonType.LeftBumper to GamepadButtonIO(),
        ButtonType.RightBumper to GamepadButtonIO(),
        ButtonType.LeftStick to GamepadButtonIO(),
        ButtonType.RightStick to GamepadButtonIO()
    )

    fun getInputValue(input: Input): Double {
        return inputValuesMap.get(input)!!
    }

    fun getButton(button: ButtonType): GamepadButtonIO {
        return buttonValuesMap.get(button)!!
    }

    abstract fun tick()
}

class GamepadButtonIO(var isPressed: Boolean = false) : Button() {
    override fun get(): Boolean {
        return isPressed
    }
}