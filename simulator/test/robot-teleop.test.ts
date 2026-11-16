import { describe, expect, it } from 'vitest';
import { createRobotTeleopControls, robotTeleopInput } from '../src/teleop/robot-controls';

function pad(): { axes: number[]; buttons: { value: number }[] } {
  return { axes: [0, 0, 0, 0], buttons: Array.from({ length: 16 }, () => ({ value: 0 })) };
}

describe('shared BioBuzzTeleOp gamepad controls', () => {
  it('ignores neutral stick noise without changing deliberate input', () => {
    const gamepad = pad();
    gamepad.axes[0] = 0.04;
    gamepad.axes[1] = -0.08;
    gamepad.axes[2] = 0.05;
    gamepad.buttons[5].value = 1;

    const neutral = robotTeleopInput(gamepad);
    expect(neutral).toMatchObject({
      forward: 0,
      strafeRight: 0,
      turnRight: 0,
      shootNectar: true,
      shootPollen: true,
    });

    gamepad.axes[0] = 0.2;
    expect(robotTeleopInput(gamepad).strafeRight).toBeCloseTo(0.9 * ((0.2 - 0.08) / 0.92) ** 2);
  });

  it('uses robot-relative joystick commands and maps RB through the shared shooter preset', () => {
    const gamepad = pad(), controls = createRobotTeleopControls();
    gamepad.axes[0] = 0.5;
    gamepad.axes[1] = -1;
    gamepad.axes[2] = -0.25;
    gamepad.buttons[5].value = 1;

    const input = robotTeleopInput(gamepad, controls);

    expect(input.forward).toBeCloseTo(0.9);
    expect(input.strafeRight).toBeCloseTo(0.9 * ((0.5 - 0.08) / 0.92) ** 2);
    expect(input.turnRight).toBeCloseTo(-0.9 * ((0.25 - 0.08) / 0.92) ** 2);
    expect(input.shootNectar).toBe(true);
    expect(input.shootPollen).toBe(true);
    expect(input.intakePower).toBeCloseTo(0.6);
  });

  it('applies the shared shooter reverse, intake stop, and intake assist controls', () => {
    const gamepad = pad(), controls = createRobotTeleopControls();
    gamepad.axes[1] = -1;
    gamepad.buttons[5].value = 1;
    gamepad.buttons[10].value = 1;
    expect(robotTeleopInput(gamepad, controls).intakePower).toBeCloseTo(0.6);

    gamepad.buttons[0].value = 1;
    expect(robotTeleopInput(gamepad, controls).intakePower).toBe(0);

    gamepad.buttons[0].value = 0;
    gamepad.buttons[5].value = 0;
    gamepad.buttons[4].value = 1;
    const reversed = robotTeleopInput(gamepad, controls);
    expect(reversed.shootNectar).toBe(false);
    expect(reversed.shootPollen).toBe(false);
    expect(reversed.intakePower).toBe(0);
  });

  it('uses the gamepad trigger and rising-edge d-pad preset adjustment', () => {
    const gamepad = pad(), controls = createRobotTeleopControls();
    gamepad.buttons[5].value = 1;
    gamepad.buttons[12].value = 1;
    robotTeleopInput(gamepad, controls);
    expect(controls.requestedShooterPower(false, true)).toBeCloseTo(0.725);
    robotTeleopInput(gamepad, controls);
    expect(controls.requestedShooterPower(false, true)).toBeCloseTo(0.725);

    gamepad.buttons[12].value = 0;
    gamepad.buttons[7].value = 0.8;
    expect(robotTeleopInput(gamepad, controls).intakePower).toBeCloseTo(0.8);
  });
});
