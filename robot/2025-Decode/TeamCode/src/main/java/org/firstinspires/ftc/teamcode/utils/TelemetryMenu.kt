package org.firstinspires.ftc.teamcode.utils

import org.firstinspires.ftc.teamcode.io.ButtonType
import org.firstinspires.ftc.teamcode.io.GamepadIO
import org.firstinspires.ftc.teamcode.io.TelemetryIO

data class TelemetryMenuItem(
    val label: String,
    val value: () -> String,
    val onDecrease: () -> Unit = {},
    val onIncrease: () -> Unit = {},
    val onSelect: (() -> Unit)? = null
)

class TelemetryMenu(
    private val title: String,
    private val items: List<TelemetryMenuItem>,
    private val controlsText: String = "Dpad up/down: select | Dpad left/right: change | A: toggle"
) {
    private var selectedIndex = 0
    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastA = false

    fun update(gamepad: GamepadIO) {
        val pressedUp = gamepad.getButton(ButtonType.DPadUp).isPressed && !lastDpadUp
        val pressedDown = gamepad.getButton(ButtonType.DPadDown).isPressed && !lastDpadDown
        val pressedLeft = gamepad.getButton(ButtonType.DPadLeft).isPressed && !lastDpadLeft
        val pressedRight = gamepad.getButton(ButtonType.DPadRight).isPressed && !lastDpadRight
        val pressedA = gamepad.getButton(ButtonType.A).isPressed && !lastA

        if (pressedUp && items.isNotEmpty()) {
            selectedIndex = (selectedIndex - 1 + items.size) % items.size
        }
        if (pressedDown && items.isNotEmpty()) {
            selectedIndex = (selectedIndex + 1) % items.size
        }
        if (pressedLeft && items.isNotEmpty()) {
            val item = items[selectedIndex]
            if (item.onSelect != null) {
                item.onSelect.invoke()
            } else {
                item.onDecrease()
            }
        }
        if ((pressedRight || pressedA) && items.isNotEmpty()) {
            val item = items[selectedIndex]
            if (item.onSelect != null) {
                item.onSelect.invoke()
            } else {
                item.onIncrease()
            }
        }

        lastDpadUp = gamepad.getButton(ButtonType.DPadUp).isPressed
        lastDpadDown = gamepad.getButton(ButtonType.DPadDown).isPressed
        lastDpadLeft = gamepad.getButton(ButtonType.DPadLeft).isPressed
        lastDpadRight = gamepad.getButton(ButtonType.DPadRight).isPressed
        lastA = gamepad.getButton(ButtonType.A).isPressed
    }

    fun render(telemetry: TelemetryIO) {
        telemetry.addData("Menu", title)
        for (i in items.indices) {
            val prefix = if (i == selectedIndex) ">" else " "
            val key = String.format("%02d", i + 1)
            telemetry.addData(key, "$prefix ${items[i].label}: ${items[i].value()}")
        }
        telemetry.addData("Controls", controlsText)
    }
}
