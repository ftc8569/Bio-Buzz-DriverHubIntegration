import { BioBuzzTeleOpBridge } from './generated/kotlin/teleop-core.mjs';
import type { Inputs } from '../sim/world';

export interface GamepadInput {
  axes: readonly number[];
  buttons: readonly { value: number }[];
}

export type RobotTeleopControls = BioBuzzTeleOpBridge;

const STICK_DEADZONE = 0.08;

export function shapeStickAxis(value: number): number {
  const clamped = Number.isFinite(value) ? Math.max(-1, Math.min(1, value)) : 0;
  const magnitude = Math.abs(clamped);
  return magnitude <= STICK_DEADZONE
    ? 0
    : Math.sign(clamped) * ((magnitude - STICK_DEADZONE) / (1 - STICK_DEADZONE)) ** 2;
}

/** Maps an FTC-standard gamepad through the shared Kotlin teleop controls. */
export function robotTeleopInput(
  pad: GamepadInput,
  controls: RobotTeleopControls = new BioBuzzTeleOpBridge(),
): Inputs {
  const pressed = (index: number) => (pad.buttons[index]?.value ?? 0) > 0.4;
  const axis = (index: number) => shapeStickAxis(pad.axes[index] ?? 0);
  const y = axis(1), forward = y === 0 ? 0 : -y, strafe = axis(0), turn = axis(2);
  const denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
  const drivePower = 0.9 * Math.max(
    Math.abs(forward + strafe + turn),
    Math.abs(forward - strafe - turn),
    Math.abs(forward - strafe + turn),
    Math.abs(forward + strafe - turn),
  ) / denominator;
  const manualMode = controls.updateShooter(pressed(3), pressed(12), pressed(13)) === 'MANUAL_POWER';
  const shooterPower = controls.requestedShooterPower(pressed(4), pressed(5));
  const feedReady = shooterPower > 0;
  const manualBlockerOpen = pressed(1);
  const minimumPower = controls.minimumIntakePower(pressed(10), drivePower);
  const rightTrigger = pad.buttons[7]?.value ?? 0, leftTrigger = pad.buttons[6]?.value ?? 0;
  const manualIntakePower = rightTrigger > 0.05 ? rightTrigger : leftTrigger > 0.05 ? -leftTrigger : 0;
  const intakePower = controls.intakePower(
    pressed(0), manualIntakePower, shooterPower, feedReady, manualBlockerOpen, manualMode, minimumPower,
  );
  const shooting = shooterPower > 0 && (feedReady || manualBlockerOpen && manualMode);

  return {
    forward: forward * 0.9,
    strafeRight: strafe * 0.9,
    turnRight: turn * 0.9,
    shootNectar: shooting,
    shootPollen: shooting,
    placeNectar: false,
    placePollen: false,
    intake: intakePower > 0 ? 'all' : 'none',
    intakePower: Math.max(0, intakePower),
  };
}

export function createRobotTeleopControls(): RobotTeleopControls {
  return new BioBuzzTeleOpBridge();
}
