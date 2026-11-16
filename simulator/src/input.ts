import type { Inputs } from './sim/world';
import { keyboardInputs } from './keyboard';
import { createRobotTeleopControls, robotTeleopInput, shapeStickAxis } from './teleop/robot-controls';

const pressed = new Set<string>();
const held = new Set<string>();
// Keys typed in a text field or a list go to that field, not to the app.
addEventListener('keydown', e => {
  if ((e.target as HTMLElement | null)?.closest?.('input:not([type=range]), select, textarea')) return;
  held.add(e.code);
  if (!e.repeat) pressed.add(e.code);
});
addEventListener('keyup', e => { held.delete(e.code); });
addEventListener('blur', () => { held.clear(); pressed.clear(); });

const startWas: boolean[] = [], viewWas: boolean[] = [];
const teleopControls = [createRobotTeleopControls(), createRobotTeleopControls()];

/** One controller's state. `id` is the name that the browser reports for it. */
export interface PadState {
  inputs: Inputs;
  id: string;
  raw: { axes: number[]; buttons: number[] };
}
export interface Frame {
  /** Controller 1 and controller 2: the first two connected gamepads in the browser's order. Null means not connected. */
  pads: [PadState | null, PadState | null];
  /** Field-oriented keyboard driving: W/S move, A/D turn, and Q/E strafe. */
  keyboard: Inputs;
  start: boolean; reset: boolean; camera: boolean; mark: boolean; review: boolean;
  /** The control bar keys: play or pause, and the previous and next mark. */
  play: boolean; prev: boolean; next: boolean;
}

/**
 * Reads the first two connected gamepads (standard mapping) and the app keys. A robot can also be assigned to keyboard.
 * Gamepads use the BioBuzzTeleOp controls from the shared Kotlin module. Start on either controller starts the MATCH,
 * and View cycles the camera.
 * Field-oriented keyboard driver: W/S forward/back, A/D turn, and Q/E strafe. Other keys: Enter starts, R resets, C cycles the camera,
 * M marks a moment, V opens the review, Space plays or pauses, and the left and right arrows go to the previous and the
 * next mark.
 */
export function readInput(): Frame {
  let start = pressed.has('Enter'), camera = pressed.has('KeyC');
  const reset = pressed.has('KeyR'), mark = pressed.has('KeyM'), review = pressed.has('KeyV'), play = pressed.has('Space'), prev = pressed.has('ArrowLeft'), next = pressed.has('ArrowRight'); pressed.clear();
  const connected = [...navigator.getGamepads()].filter((g): g is Gamepad => !!g && g.connected).slice(0, 2);
  const pads = [0, 1].map(i => {
    const pad = connected[i]; if (!pad) return null; const b = (n: number) => (pad.buttons[n]?.value ?? 0) > 0.4;
    if (b(9) && !startWas[i]) start = true; startWas[i] = b(9);
    if (b(8) && !viewWas[i]) camera = true; viewWas[i] = b(8);
    return {
      id: pad.id,
      inputs: robotTeleopInput(pad, teleopControls[i]),
      raw: { axes: Array.from(pad.axes, shapeStickAxis), buttons: pad.buttons.map(button => button.value) },
    };
  }) as [PadState | null, PadState | null];
  return { pads, keyboard: keyboardInputs(held), start, reset, camera, mark, review, play, prev, next };
}
