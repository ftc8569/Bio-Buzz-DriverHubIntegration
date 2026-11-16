export interface BlueStrategy {
  name: string;
  autoBySlot: readonly [string, string];
  flowerStartSec: number;
  defenseBySlot: readonly ['none' | 'full' | 'opportunistic', 'none' | 'full' | 'opportunistic'];
}

const STRATEGIES: readonly BlueStrategy[] = [
  { name: 'Wall sweep', autoBySlot: ['wall-sweep-pair-right', 'wall-sweep-pair-left'], flowerStartSec: 0, defenseBySlot: ['none', 'none'] },
  { name: 'Lane sweep with opportunistic defense', autoBySlot: ['lane-sweep-pair-right', 'lane-sweep-pair-left'], flowerStartSec: 45, defenseBySlot: ['opportunistic', 'none'] },
  { name: 'Solo tip cycles', autoBySlot: ['solo-two-tip-sweep', 'solo-two-tip-sweep'], flowerStartSec: 30, defenseBySlot: ['none', 'none'] },
  { name: 'Wall sweep with a dedicated defender', autoBySlot: ['wall-sweep-pair-right', 'wall-sweep-pair-left'], flowerStartSec: 66, defenseBySlot: ['none', 'full'] },
  { name: 'Leave and park', autoBySlot: ['leave-and-park', 'leave-and-park'], flowerStartSec: 0, defenseBySlot: ['none', 'opportunistic'] },
];

/** Selects a repeatable, match-seed-dependent strategy for the blue alliance. */
export function blueStrategyForSeed(seed: number): BlueStrategy {
  let value = Number.isFinite(seed) ? Math.trunc(seed) >>> 0 : 1;
  value ^= value << 13;
  value ^= value >>> 17;
  value ^= value << 5;
  return STRATEGIES[(value >>> 0) % STRATEGIES.length];
}
