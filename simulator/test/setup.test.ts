import { describe, expect, it } from 'vitest';
import { REF_ERR, assignDriver, defaultBot, sanitize, type BotSetup } from '../src/setup';

describe('sanitize', () => {
  it('keeps robot participation settings, while keeping the primary robot on the field', () => {
    expect(defaultBot(1).active).toBe(true);
    expect(sanitize({ ...defaultBot(1), active: false }, 1).active).toBe(false);
    expect(sanitize({ ...defaultBot(0), active: false }, 0).active).toBe(true);
  });

  it('uses field-oriented driving, including for stored robot-centric setups', () => {
    expect(defaultBot(0).stickFrame).toBe('field');
    expect(sanitize({ ...defaultBot(0), stickFrame: 'robot' }, 0).stickFrame).toBe('field');
  });

  it('maps a stored spreadX to the three launcher errors once, and then drops it', () => {
    const stored = { ...defaultBot(0), spreadX: 2 } as BotSetup & { spreadX?: number };
    const once = sanitize(stored, 0);
    expect([once.errElevDeg, once.errAzimDeg, once.errSpeed]).toEqual([REF_ERR.errElevDeg * 2, REF_ERR.errAzimDeg * 2, REF_ERR.errSpeed * 2]);
    expect('spreadX' in once).toBe(false);
    // The robot config popup writes the chip values into the setup and sanitizes it again (#8).
    const edited = sanitize({ ...once, errElevDeg: 3, errAzimDeg: 3.6, errSpeed: 0.24 }, 0);
    expect([edited.errElevDeg, edited.errAzimDeg, edited.errSpeed]).toEqual([3, 3.6, 0.24]);
  });
});

describe('assignDriver', () => {
  it('assigns the keyboard to one red robot at a time', () => {
    const bots = [0, 1, 2, 3].map(defaultBot);
    assignDriver(bots, 0, 'keyboard');
    assignDriver(bots, 1, 'keyboard');
    expect(bots.map(b => b.driver)).toEqual(['planner', 'keyboard', 'planner', 'planner']);
  });
});
