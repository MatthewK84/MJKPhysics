/** The scene's colors, from the design tokens. */
import { Color } from 'three/webgpu';

import type { AirframeColors, DetailColors } from './airframe/materials.ts';
import type { SceneryColors } from './scene.ts';

/** The color in tokens.css called `--<name>`. */
export function tokenColor(name: string): Color {
  const value = getComputedStyle(document.documentElement).getPropertyValue(`--${name}`);
  return new Color(value.trim());
}

/** The color in tokens.css called `--scene-<name>`. */
export function sceneColor(name: string): Color {
  return tokenColor(`scene-${name}`);
}

function detailColors(): DetailColors {
  return {
    rubber: sceneColor('rubber'),
    mount: sceneColor('mount'),
    steel: sceneColor('steel'),
    copper: sceneColor('copper'),
    gold: sceneColor('gold'),
    board: sceneColor('power-board'),
    connector: sceneColor('connector'),
    label: sceneColor('label'),
    redWire: sceneColor('red-wire'),
    redLamp: sceneColor('red-lamp'),
    greenLamp: sceneColor('green-lamp'),
    blueLamp: sceneColor('blue-lamp'),
  };
}

/** The colors of a vehicle's parts. */
export function airframeColors(): AirframeColors {
  return {
    frame: {
      'carbon-fiber': sceneColor('carbon-fiber'),
      aluminum: sceneColor('aluminum'),
      'circuit-board': sceneColor('circuit-board'),
      foam: sceneColor('foam'),
      plastic: sceneColor('plastic'),
      composite: sceneColor('composite'),
    },
    print: sceneColor('print'),
    trim: sceneColor('trim'),
    motor: sceneColor('motor'),
    battery: sceneColor('battery'),
    propeller: sceneColor('propeller'),
    front: sceneColor('front'),
    detail: detailColors(),
  };
}

/** The colors of what is around a flight. */
export function sceneryColors(): SceneryColors {
  return {
    building: sceneColor('building'),
    pole: sceneColor('pole'),
    trunk: sceneColor('trunk'),
    crown: sceneColor('crown'),
    net: sceneColor('net'),
    rope: sceneColor('rope'),
    load: sceneColor('load'),
    vehicle: airframeColors(),
  };
}
