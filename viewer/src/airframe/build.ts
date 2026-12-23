/** Builds a vehicle to draw from its airframe's shape (#36). */
import { Color, Group, InstancedMesh, Matrix4, Mesh, Quaternion, Vector3 } from 'three/webgpu';
import type { BufferGeometry, Material, Object3D } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import { propellerGeometry } from './blade.ts';
import { frameGeometries } from './frame.ts';
import type { PartKind } from './frame.ts';
import { aluminum, frameMaterial, plastic } from './materials.ts';
import type { AirframeColors } from './materials.ts';
import type { AirframeShape, PropellerShape, RotorShape, Spin } from './shape.ts';

/** The most draw calls an airframe may take, shadows apart. */
export const DRAW_CALL_BUDGET = 10;

const SPINS: readonly Spin[] = ['cw', 'ccw'];
const UP = new Vector3(0, 1, 0);

function part(geometry: BufferGeometry, material: Material, name: string): Mesh {
  const mesh = new Mesh(geometry, material);
  mesh.name = name;
  return mesh;
}

/** From a propeller around the origin, thrust upward, to its place on the vehicle. */
function placed({ hub, axis }: RotorShape): Matrix4 {
  const thrust = new Vector3(...toRenderPosition(axis));
  return new Matrix4().compose(
    new Vector3(...toRenderPosition(hub)),
    new Quaternion().setFromUnitVectors(UP, thrust),
    new Vector3(1, 1, 1),
  );
}

/** The propellers of one kind that turn `spin`, drawn in one call; none if there are none. */
function propellers(shape: PropellerShape, spin: Spin, material: Material): readonly Mesh[] {
  const rotors = shape.rotors.filter((rotor) => rotor.spin === spin);
  if (rotors.length === 0) {
    return [];
  }
  const mesh = new InstancedMesh(propellerGeometry(shape, spin), material, rotors.length);
  rotors.forEach((rotor, place) => {
    mesh.setMatrixAt(place, placed(rotor));
  });
  mesh.name = `propellers-${spin}`;
  return [mesh];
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

/**
 * The vehicle around its center of mass, at its real size. A `model`, on the screen's axes, takes the
 * place of every part that does not turn. Fails if the vehicle would take too many draw calls.
 */
export function buildAirframe(shape: AirframeShape, colors: AirframeColors, model?: Group): Group {
  const blades = plastic(colors.propeller, 0.35);
  const parts = model === undefined ? generatedParts(shape, colors) : [placedModel(model, shape)];
  const group = new Group();
  group.add(
    ...parts,
    ...shape.propellers.flatMap((propeller) =>
      SPINS.flatMap((spin) => propellers(propeller, spin, blades)),
    ),
  );
  const drawn = meshes(group);
  if (drawn.length > DRAW_CALL_BUDGET) {
    throw new RangeError(
      `The vehicle takes ${String(drawn.length)} draw calls, more than ${String(DRAW_CALL_BUDGET)}. ` +
        'Merge the parts of its model that share a material.',
    );
  }
  for (const mesh of drawn) {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
  }
  return group;
}
