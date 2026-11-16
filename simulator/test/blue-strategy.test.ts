import { describe, expect, it } from 'vitest';
import { blueStrategyForSeed } from '../src/auto/blue-strategy';

describe('blue alliance strategies', () => {
  it('selects a repeatable strategy from the match seed', () => {
    expect(blueStrategyForSeed(42)).toEqual(blueStrategyForSeed(42));
    expect(blueStrategyForSeed(42).autoBySlot).toHaveLength(2);
  });

  it('varies the blue strategy between match seeds', () => {
    const names = new Set(Array.from({ length: 30 }, (_, seed) => blueStrategyForSeed(seed + 1).name));
    expect(names.size).toBeGreaterThan(1);
  });
});
