import { describe, expect, it } from 'vitest';
import { fieldOriented } from '../src/sim/drivetrain';

describe('fieldOriented', () => {
  it('keeps translation unchanged when the robot faces the field-forward direction', () => {
    expect(fieldOriented({ forward: 1, strafeRight: 0.25, turnRight: -0.5 }, 0)).toEqual({
      forward: 1, strafeRight: 0.25, turnRight: -0.5,
    });
  });

  it('rotates field translation into robot coordinates without changing turn input', () => {
    const cmd = fieldOriented({ forward: 1, strafeRight: 0, turnRight: 0.4 }, Math.PI / 2);
    expect(cmd.forward).toBeCloseTo(0);
    expect(cmd.strafeRight).toBeCloseTo(1);
    expect(cmd.turnRight).toBe(0.4);
  });
});
