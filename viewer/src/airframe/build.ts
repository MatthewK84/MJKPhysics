/** Builds a vehicle to draw from its airframe's shape (#36). */
import { Color, Group, Mesh, Vector3 } from 'three/webgpu';
import type { BufferGeometry, Material, Object3D } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { RotorTurn } from '../interpolate.ts';
import type { Shutter } from '../light/camera.ts';
import { fittingsMaterial } from './detail/finish.ts';
import { finishesOf } from './detail/parts.ts';
import type { PartKind } from './detail/parts.ts';
import { frameGeometries } from './frame.ts';
import { frameMaterial } from './materials.ts';
import type { AirframeColors } from './materials.ts';
import { buildPropellers } from './propeller.ts';
import type { AirframeShape, SurfaceShape } from './shape.ts';
import { controlSurface } from './wing.ts';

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
  const fittings = fittingsMaterial();
  return { frame: frameMaterial(kind, base, colors), fittings, battery: fittings };
}

/** Everything that does not turn, made from the shape's sizes. */
function generatedParts(
  shape: AirframeShape,
  materials: Readonly<Record<PartKind, Material>>,
  colors: AirframeColors,
): readonly Mesh[] {
  return Array.from(
    frameGeometries(shape, finishesOf(colors)),
    ([kind, geometry]: [PartKind, BufferGeometry]) => part(geometry, materials[kind], kind),
  );
}

/** A control surface on its hinge. */
interface Hinged {
  readonly mesh: Mesh;
  /** Its place in the airframe file, from 0. */
  readonly index: number;
  /** The hinge line's direction, on the screen's axes. */
  readonly axis: Vector3;
}

/** The control surfaces, each a mesh with its origin on its hinge line. */
function hingedParts(shape: AirframeShape, material: Material): readonly Hinged[] {
  return shape.surfaces.flatMap(({ index, name, hinge, axis }: SurfaceShape) => {
    const geometry = controlSurface(shape, index);
    if (geometry === undefined) {
      return [];
    }
    const place = new Vector3(...toRenderPosition(hinge));
    const mesh = part(geometry.translate(-place.x, -place.y, -place.z), material, name);
    mesh.position.copy(place);
    return { mesh, index, axis: new Vector3(...toRenderPosition(axis)) };
  });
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
  /** Turns the control surfaces to `angles`, in the airframe file's order, in radians. */
  readonly deflect: (angles: readonly number[]) => void;
  /** Draws the battery in its place, or not once it has come off. A model's own stays. */
  readonly holdBattery: (isHeld: boolean) => void;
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
  const materials = partMaterials(shape, colors);
  const parts =
    model === undefined ? generatedParts(shape, materials, colors) : [placedModel(model, shape)];
  const hinged = hingedParts(shape, materials.frame);
  const propellers = shape.propellers.map((kind) => buildPropellers(kind, colors.propeller));
  const group = new Group();
  group.add(
    ...parts,
    ...hinged.map(({ mesh }) => mesh),
    ...propellers.flatMap(({ meshes: turning }) => turning),
  );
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
    holdBattery: (isHeld): void => {
      for (const own of parts.filter(({ name }) => name === 'battery')) {
        own.visible = isHeld;
      }
    },
    deflect: (angles): void => {
      for (const { mesh, index, axis } of hinged) {
        mesh.quaternion.setFromAxisAngle(axis, angles[index] ?? 0);
      }
    },
  };
}
