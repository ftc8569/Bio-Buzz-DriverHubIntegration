import { describe, expect, it } from 'vitest';
import { REF_ERR, assignDriver, defaultBot, robotConfig, sanitize, type BotSetup } from '../src/setup';

describe('sanitize', () => {
  it('defaults every robot to a turret-mounted single FIFO shooter', () => {
    for (let i = 0; i < 4; i++) {
      const bot = sanitize({ ...defaultBot(i), shooter: 'catapult', turret: false, dualShooter: true }, i);
      const config = robotConfig(bot);
      expect([bot.shooter, bot.turret, bot.dualShooter]).toEqual(['fifo', true, false]);
      expect([config.shooter.type, config.shooter.turret, config.shooter.dualSided]).toEqual(['fifo', true, false]);
    }
  });

  it('reserves Controller 1 for R0, including in saved setups', () => {
    expect(defaultBot(0).driver).toBe('pad1');
    expect(sanitize({ ...defaultBot(0), driver: 'keyboard' }, 0).driver).toBe('pad1');
    expect(sanitize({ ...defaultBot(1), driver: 'pad1' }, 1).driver).toBe('planner');
  });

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
  it('keeps Controller 1 on R0 and does not assign it to another robot', () => {
    const bots = [0, 1, 2, 3].map(defaultBot);
    assignDriver(bots, 1, 'pad1');
    expect(bots.map(b => b.driver)).toEqual(['pad1', 'planner', 'planner', 'planner']);
    assignDriver(bots, 0, 'keyboard');
    expect(bots[0].driver).toBe('pad1');
  });

  it('assigns the keyboard to one red robot at a time', () => {
    const bots = [0, 1, 2, 3].map(defaultBot);
    assignDriver(bots, 1, 'keyboard');
    expect(bots.map(b => b.driver)).toEqual(['pad1', 'keyboard', 'planner', 'planner']);
  });
});
