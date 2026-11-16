import { describe, expect, it } from 'vitest';
import { keyboardInputs } from '../src/keyboard';

describe('keyboardInputs', () => {
  it('maps WASD movement and Q/E strafing to the drive axes', () => {
    expect(keyboardInputs(new Set(['KeyW', 'KeyA', 'KeyQ']))).toMatchObject({
      forward: 1, turnRight: -1, strafeRight: -1,
    });
    expect(keyboardInputs(new Set(['KeyS', 'KeyD', 'KeyE']))).toMatchObject({
      forward: -1, turnRight: 1, strafeRight: 1,
    });
  });

  it('maps the left and right arrow keys to lateral movement', () => {
    expect(keyboardInputs(new Set(['ArrowLeft']))).toMatchObject({ strafeRight: -1 });
    expect(keyboardInputs(new Set(['ArrowRight']))).toMatchObject({ strafeRight: 1 });
    expect(keyboardInputs(new Set(['ArrowRight', 'KeyE']))).toMatchObject({ strafeRight: 1 });
  });

  it('returns neutral drive inputs when no movement key is held', () => {
    expect(keyboardInputs(new Set())).toMatchObject({
      forward: 0, turnRight: 0, strafeRight: 0,
      shootNectar: false, shootPollen: false, placeNectar: false, placePollen: false,
    });
  });
});
