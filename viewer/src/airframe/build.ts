/** Builds a vehicle to draw from its airframe's shape (#36). */
import { Color, Group, Mesh } from 'three/webgpu';
import type { BufferGeometry, Material, Object3D } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { RotorTurn } from '../interpolate.ts';
import type { Shutter } from '../light/camera.ts';
import { frameGeometries } from './frame.ts';
import type { PartKind } from './frame.ts';
import { aluminum, frameMaterial, plastic } from './materials.ts';
import type { AirframeColors } from './materials.ts';
import { buildPropellers } from './propeller.ts';
import type { AirframeShape } from './shape.ts';

/** The most draw calls an airframe may take, shadows apart. */
export const DRAW_CALL_BUDGET = 10;

function part(geometry: BufferGeometry, material: Material, name: string): Mesh {
  const mesh = new Mesh(geometry, material);
  mesh.name = name;
  return mesh;
}

function partMaterials(
  { frameMaterial: kind, color }: AirframeShape,
  colors: AirframeColors,
): Readonly<Record<PartKind, Material>> {
  const base = color === undefined ? colors.frame[kind] : new Color(color);
  return {
    frame: frameMaterial(kind, base, colors),
    trim: plastic(colors.trim),
    motor: aluminum(colors.motor),
    battery: plastic(colors.battery, 0.3),
    front: plastic(colors.front),
  };
}

/** The body, arms, motors, battery and landing gear, made from the shape's sizes. */
function generatedParts(shape: AirframeShape, colors: AirframeColors): readonly Mesh[] {
  const materials = partMaterials(shape, colors);
  return Array.from(frameGeometries(shape), ([kind, geometry]: [PartKind, BufferGeometry]) =>
    part(geometry, materials[kind], kind),
  );
}

/** `model` with its origin at the airframe's reference point. */
function placedModel(model: Group, { reference }: AirframeShape): Group {
  const place = new Group();
  place.position.set(...toRenderPosition(reference));
  return place.add(model);
}

/** Everything in `vehicle` that takes a draw call of its own. */
function meshes(vehicle: Object3D): readonly Object3D[] {
  const found: Object3D[] = [];
  vehicle.traverse((object) => {
    if (object instanceof Mesh) {
      found.push(object);
    }
  });
  return found;
}

/** A vehicle to draw. */
export interface Vehicle {
  /** Around the center of mass, at its real size. */
  readonly group: Group;
  /** Turns the propellers to `turns`, in the airframe file's order, as `shutter` sees them. */
  readonly turn: (turns: readonly RotorTurn[], shutter: Shutter) => void;
}

/** Fails if `drawn` is too much to draw. */
function checkBudget(drawn: readonly Object3D[]): void {
  if (drawn.length > DRAW_CALL_BUDGET) {
    throw new RangeError(
      `The vehicle takes ${String(drawn.length)} draw calls, more than ${String(DRAW_CALL_BUDGET)}. ` +
        'Merge the parts of its model that share a material.',
    );
  }
}

/**
 * Builds the vehicle, its propellers standing still. A `model`, on the screen's axes, takes the place
 * of every part that does not turn. Fails if the vehicle would take too many draw calls.
 */
export function buildAirframe(
  shape: AirframeShape,
  colors: AirframeColors,
  model?: Group,
): Vehicle {
  const parts = model === undefined ? generatedParts(shape, colors) : [placedModel(model, shape)];
  const propellers = shape.propellers.map((kind) => buildPropellers(kind, colors.propeller));
  const group = new Group();
  group.add(...parts, ...propellers.flatMap(({ meshes: turning }) => turning));
  const drawn = meshes(group);
  checkBudget(drawn);
  for (const mesh of drawn) {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
  }
  return {
    group,
    turn: (turns, shutter): void => {
      for (const kind of propellers) {
        kind.turn(turns, shutter);
      }
    },
  };
}
