/**
 * What an airframe is made of (#36). Every pattern is computed, so there are no pictures to load
 * and no maker's marks.
 *
 * Patterns are laid out in meters. Where one is finer than the screen's points it fades to its
 * average, because it would flicker otherwise.
 */
import { MeshPhysicalNodeMaterial, MeshStandardNodeMaterial } from 'three/webgpu';
import type { Color, Node } from 'three/webgpu';
import {
  abs,
  color,
  float,
  floor,
  fract,
  fwidth,
  hash,
  max,
  mix,
  mod,
  mx_worley_noise_float,
  smoothstep,
  step,
  uv,
  vec2,
} from 'three/tsl';

import type { FrameMaterial } from './shape.ts';

/** The colors of the vehicle's parts. */
export interface AirframeColors {
  /** The body and arms, if the airframe file gives no color. */
  readonly frame: Readonly<Record<FrameMaterial, Color>>;
  /** Printing on a circuit board. */
  readonly print: Color;
  /** Molded parts: mounts, feet and housings. */
  readonly trim: Color;
  readonly motor: Color;
  readonly battery: Color;
  readonly propeller: Color;
  /** The bands that mark the front. */
  readonly front: Color;
  readonly detail: DetailColors;
}

/** The colors of the smallest parts. */
export interface DetailColors {
  /** Foam, straps, chips and black wires. */
  readonly rubber: Color;
  /** The clips that hold a palm-size quadrotor's motors. */
  readonly mount: Color;
  readonly steel: Color;
  readonly copper: Color;
  readonly gold: Color;
  readonly board: Color;
  readonly connector: Color;
  readonly label: Color;
  readonly redWire: Color;
  readonly redLamp: Color;
  readonly greenLamp: Color;
  readonly blueLamp: Color;
}

/** The width of a carbon tow. */
const TOW_M = 0.002;
/** The spacing of parts printed on a circuit board. */
const PRINT_M = 0.003;
/** The size of a foam's beads. */
const BEAD_M = 0.004;

/** The place on a part in cells of `cellM`, and how clearly a cell can be seen, from 0 to 1. */
function cells(cellM: number): {
  readonly place: Node<'vec2'>;
  readonly clarity: Node<'float'>;
} {
  const place = uv().div(cellM);
  const change = fwidth(place);
  return { place, clarity: float(1).sub(smoothstep(0.3, 1, max(change.x, change.y))) };
}

/** Carbon fiber in a 2×2 twill under clear resin: each tow is brightest across its fibers. */
export function carbonFiber(base: Color): MeshPhysicalNodeMaterial {
  const { place, clarity } = cells(TOW_M);
  const cell = floor(place);
  const lengthwise = step(mod(cell.x.add(cell.y), 4), 1.5);
  const material = new MeshPhysicalNodeMaterial({ roughness: 0.4, clearcoat: 0.7 });
  material.clearcoatRoughness = 0.12;
  material.colorNode = color(base).mul(mix(1, mix(0.7, 1.3, lengthwise), clarity));
  material.anisotropyNode = mix(vec2(0, 0.7), vec2(0.7, 0), lengthwise).mul(clarity);
  return material;
}

/** Anodized aluminum, brushed along the part. */
export function aluminum(base: Color): MeshPhysicalNodeMaterial {
  const material = new MeshPhysicalNodeMaterial({ color: base, metalness: 1, roughness: 0.4 });
  material.anisotropy = 0.5;
  return material;
}

/** A circuit board: solder mask, with outlines of parts printed on some cells. */
export function circuitBoard(base: Color, print: Color): MeshStandardNodeMaterial {
  const { place, clarity } = cells(PRINT_M);
  const cell = floor(place);
  const chosen = step(0.55, hash(cell.x.mul(57).add(cell.y).add(1000)));
  const offset = abs(fract(place).sub(0.5));
  const edge = max(offset.x.sub(0.32), offset.y.sub(0.2));
  const line = float(1).sub(smoothstep(0.03, 0.06, abs(edge)));
  const material = new MeshStandardNodeMaterial({ roughness: 0.35 });
  material.colorNode = mix(color(base), color(print), line.mul(chosen).mul(clarity).mul(0.8));
  return material;
}

/** Expanded polypropylene: matte beads pressed together. */
export function foam(base: Color): MeshStandardNodeMaterial {
  const { place, clarity } = cells(BEAD_M);
  const material = new MeshStandardNodeMaterial({ roughness: 0.95 });
  const bead = mix(1.05, 0.85, mx_worley_noise_float(place));
  material.colorNode = color(base).mul(mix(1, bead, clarity));
  return material;
}

/** Molded plastic. */
export function plastic(base: Color, roughness = 0.5): MeshStandardNodeMaterial {
  return new MeshStandardNodeMaterial({ color: base, roughness });
}

/** Painted fiberglass, under clear lacquer. */
export function composite(base: Color): MeshPhysicalNodeMaterial {
  const material = new MeshPhysicalNodeMaterial({ color: base, roughness: 0.45, clearcoat: 0.5 });
  material.clearcoatRoughness = 0.15;
  return material;
}

/** The material of the body and arms, in `base`. */
export function frameMaterial(
  kind: FrameMaterial,
  base: Color,
  { print }: AirframeColors,
): MeshStandardNodeMaterial {
  switch (kind) {
    case 'carbon-fiber':
      return carbonFiber(base);
    case 'aluminum':
      return aluminum(base);
    case 'circuit-board':
      return circuitBoard(base, print);
    case 'foam':
      return foam(base);
    case 'plastic':
      return plastic(base);
    case 'composite':
      return composite(base);
  }
}
