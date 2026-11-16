import { NO_INPUT, type Inputs } from './sim/world';

/** Maps held keyboard keys to the keyboard driver's drive command. */
export function keyboardInputs(keys: ReadonlySet<string>): Inputs {
  const axis = (positive: string[], negative: string[]) =>
    Number(positive.some(key => keys.has(key))) - Number(negative.some(key => keys.has(key)));
  return {
    ...NO_INPUT,
    forward: axis(['KeyW'], ['KeyS']),
    turnRight: axis(['KeyD'], ['KeyA']),
    strafeRight: axis(['KeyE', 'ArrowRight'], ['KeyQ', 'ArrowLeft']),
  };
}
