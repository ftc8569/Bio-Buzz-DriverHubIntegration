import type { Inputs } from '../sim/world';

export interface SimPose {
  x: number;
  z: number;
  heading: number;
}

interface JvmOutput {
  forward: number;
  strafeRight: number;
  turnRight: number;
  intakePower: number;
  shooting: boolean;
}

/** Uses the local FTC JVM bridge when available; the generated Kotlin/JS controls remain the offline fallback. */
export class JvmTeleopBridge {
  private readonly outputs = new Map<number, Inputs>();
  private readonly pending = new Set<number>();
  private connected = false;
  private attempted = false;
  private readonly localHost = typeof location !== 'undefined' &&
    ['localhost', '127.0.0.1', '[::1]'].includes(location.hostname);

  get status(): string {
    if (!this.localHost) return 'browser controls';
    if (this.connected) return 'JVM OpMode';
    return this.attempted ? 'JVM bridge offline' : 'JVM bridge starting';
  }

  input(robot: number, raw: { axes: number[]; buttons: number[] } | null,
        pose: SimPose, dt: number): Inputs | undefined {
    if (!this.localHost || this.pending.has(robot)) return this.outputs.get(robot);
    this.pending.add(robot);
    this.attempted = true;
    const form = new URLSearchParams({
      axes: (raw?.axes ?? [0, 0, 0, 0]).join(','),
      buttons: (raw?.buttons ?? []).join(','),
      x: String(pose.x),
      z: String(pose.z),
      heading: String(pose.heading),
      dt: String(dt),
    });
    void fetch(`http://127.0.0.1:8765/tick?robot=${robot}`, {
      method: 'POST',
      headers: { 'content-type': 'application/x-www-form-urlencoded' },
      body: form,
    }).then(async response => {
      if (!response.ok) throw new Error(`JVM bridge returned ${response.status}`);
      const output = await response.json() as JvmOutput;
      if (![output.forward, output.strafeRight, output.turnRight, output.intakePower].every(Number.isFinite)) {
        throw new Error('JVM bridge returned non-finite motor output');
      }
      this.connected = true;
      this.outputs.set(robot, {
        forward: output.forward,
        strafeRight: output.strafeRight,
        turnRight: output.turnRight,
        shootNectar: output.shooting,
        shootPollen: output.shooting,
        placeNectar: false,
        placePollen: false,
        intake: output.intakePower > 0 ? 'all' : 'none',
        intakePower: Math.max(0, output.intakePower),
      });
    }).catch(() => {
      this.connected = false;
    }).finally(() => this.pending.delete(robot));
    return this.outputs.get(robot);
  }
}
