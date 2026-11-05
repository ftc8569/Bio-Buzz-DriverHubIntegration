import { describe, expect, it } from 'vitest';
import { scoreEvents } from '../src/review';

describe('scoreEvents', () => {
  it('finds score changes with the alliance deltas and frame index', () => {
    expect(scoreEvents([
      { t: 0, score: { red: 0, blue: 0 } },
      { t: 0.1, score: { red: 10, blue: 0 } },
      { t: 0.2, score: { red: 10, blue: 20 } },
      { t: 0.3, score: { red: 5, blue: 20 } },
    ])).toEqual([
      { index: 1, t: 0.1, red: 10, blue: 0, score: { red: 10, blue: 0 } },
      { index: 2, t: 0.2, red: 0, blue: 20, score: { red: 10, blue: 20 } },
      { index: 3, t: 0.3, red: -5, blue: 0, score: { red: 5, blue: 20 } },
    ]);
  });
});
