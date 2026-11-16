import RAPIER from '@dimforge/rapier3d/rapier.js';
import { describe, expect, it } from 'vitest';
import { MATCH } from '../src/sim/config';
import { DT, NO_INPUT, Sim } from '../src/sim/world';

describe('match phase sound cues', () => {
  it('emits each cue at its match-clock boundary without overlapping the AUTO-end cue', () => {
    const sim = new Sim(RAPIER, undefined, 'full');
    sim.start();
    expect(sim.events.splice(0)).toEqual(['match_start']);

    sim.clock = DT / 2;
    sim.step(NO_INPUT);
    expect(sim.phase).toBe('transition');
    expect(sim.events.splice(0)).toEqual(['auto_end']);

    sim.clock = MATCH.transition - 1 + DT / 2;
    sim.step(NO_INPUT);
    expect(sim.events.splice(0)).toEqual(['pick_up_controllers']);

    sim.clock = 3 + DT / 2;
    sim.step(NO_INPUT);
    expect(sim.events.splice(0)).toEqual(['countdown']);

    sim.clock = DT / 2;
    sim.step(NO_INPUT);
    expect(sim.phase).toBe('teleop');
    expect(sim.events.splice(0)).toEqual(['teleop_start']);

    sim.clock = MATCH.flowerUnlock + DT / 2;
    sim.step(NO_INPUT);
    expect(sim.events.splice(0)).toEqual(['flowers_unlock']);

    sim.clock = MATCH.endgame + DT / 2;
    sim.step(NO_INPUT);
    expect(sim.events.splice(0)).toEqual(['endgame']);

    sim.clock = DT / 2;
    sim.step(NO_INPUT);
    expect(sim.phase).toBe('post');
    expect(sim.events.splice(0)).toEqual(['match_end']);
  });
});
