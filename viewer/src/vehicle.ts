/**
 * The stand-in vehicle: a body, four arms with rotors, and a marked nose.
 *
 * It is the same for every scenario and not to scale. Real shapes come from the airframe file
 * with #36. Places are in body axes (forward, right, down) and go through `toRenderPosition`;
 * a box's three sizes are along the screen's axes: right, up and back.
 */
import {
  BoxGeometry,
  ConeGeometry,
  CylinderGeometry,
  Group,
  Mesh,
  MeshStandardNodeMaterial,
} from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';

import { toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';

/** The colors of the vehicle's parts. */
export interface VehicleColors {
  readonly frame: Color;
  readonly rotor: Color;
  readonly nose: Color;
}

/** From the center to each rotor, forward and to the side, in meters. */
export const ARM_M = 0.18;
export const ROTOR_RADIUS_M = 0.13;
const ROTOR_SEGMENTS = 32;
const NOSE_SEGMENTS = 16;

function part(geometry: BufferGeometry, color: Color, at: NedVector): Mesh {
  const mesh = new Mesh(geometry, new MeshStandardNodeMaterial({ color, roughness: 0.6 }));
  mesh.position.set(...toRenderPosition(at));
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

/** An arm across the vehicle, through the two rotors `turn` radians from the nose. */
function arm(turn: number, color: Color): Mesh {
  const mesh = part(new BoxGeometry(0.03, 0.02, 2 * Math.SQRT2 * ARM_M), color, [0, 0, 0]);
  mesh.rotation.y = turn;
  return mesh;
}

function rotor(forward: number, right: number, color: Color): Mesh {
  const disk = new CylinderGeometry(ROTOR_RADIUS_M, ROTOR_RADIUS_M, 0.008, ROTOR_SEGMENTS);
  return part(disk, color, [forward, right, -0.04]);
}

/** Builds the vehicle around its center of mass. */
export function buildVehicle(colors: VehicleColors): Group {
  const nose = part(new ConeGeometry(0.045, 0.2, NOSE_SEGMENTS), colors.nose, [0.2, 0, -0.01]);
  // A cone points up; tip it forward.
  nose.rotation.x = -Math.PI / 2;
  const group = new Group();
  group.add(
    part(new BoxGeometry(0.1, 0.06, 0.2), colors.frame, [0, 0, 0]),
    arm(Math.PI / 4, colors.frame),
    arm(-Math.PI / 4, colors.frame),
    rotor(ARM_M, ARM_M, colors.rotor),
    rotor(ARM_M, -ARM_M, colors.rotor),
    rotor(-ARM_M, ARM_M, colors.rotor),
    rotor(-ARM_M, -ARM_M, colors.rotor),
    nose,
  );
  return group;
}
