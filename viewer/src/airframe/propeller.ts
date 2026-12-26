/**
 * Propellers that turn (#37): blades while they turn slowly for the camera's shutter, their blur when
 * they turn fast, and hubs, which look the same at any angle.
 */
import {
  DynamicDrawUsage,
  InstancedBufferAttribute,
  InstancedMesh,
  Matrix4,
  Mesh,
  MeshStandardNodeMaterial,
  Quaternion,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry, Color, Material } from 'three/webgpu';
import { attribute, uniform } from 'three/tsl';

import { toRenderPosition } from '../frames.ts';
import type { RotorTurn } from '../interpolate.ts';
import type { Shutter } from '../light/camera.ts';
import { bladesGeometry, hubGeometry } from './blade.ts';
import { MOTION, OPACITY, blurGeometry, blurMaterial, dotted } from './blur.ts';
import type { Readout } from './blur.ts';
import { bladeSpacing, blurShare, sweepOf } from './coverage.ts';
import { plastic } from './materials.ts';
import type { PropellerShape, RotorShape, Spin } from './shape.ts';

const SPINS: readonly Spin[] = ['cw', 'ccw'];
const UP = new Vector3(0, 1, 0);
const ROUGHNESS = 0.35;
const NUMBERS_OF_A_MOTION = 4;
/** The place of a propeller that has come off: it is drawn as nothing there. */
const NOWHERE = new Matrix4().makeScale(0, 0, 0);

/** Which way a rotor turns about its thrust: 1 is counterclockwise seen from above. */
function sense(spin: Spin): number {
  return spin === 'ccw' ? 1 : -1;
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

/** One number or more for each of `rotors`, changed for every picture. */
function perRotor(rotors: readonly RotorShape[], numbers: number): InstancedBufferAttribute {
  const attributeOf = new InstancedBufferAttribute(
    new Float32Array(rotors.length * numbers),
    numbers,
  );
  attributeOf.setUsage(DynamicDrawUsage);
  return attributeOf;
}

/** `geometry` once for each of `rotors`, in one draw call. */
function atRotors(
  rotors: readonly RotorShape[],
  geometry: BufferGeometry,
  material: Material,
  name: string,
): InstancedMesh {
  const mesh = new InstancedMesh(geometry, material, rotors.length);
  rotors.forEach((rotor, place) => {
    mesh.setMatrixAt(place, placed(rotor));
  });
  mesh.name = name;
  return mesh;
}

/** Where `rotor`'s propeller goes: nowhere once it has come off. */
function home(rotor: RotorShape, turns: readonly RotorTurn[]): Matrix4 {
  return turns[rotor.index]?.isBare === true ? NOWHERE : placed(rotor);
}

/** Blades of `base` color that fade as their blur takes over. */
function bladesMaterial(base: Color): MeshStandardNodeMaterial {
  const shown = attribute<'float'>(OPACITY, 'float');
  const material = new MeshStandardNodeMaterial({
    color: base,
    roughness: ROUGHNESS,
    transparent: true,
  });
  material.opacityNode = shown;
  material.maskShadowNode = dotted(shown);
  return material;
}

/** The motion of the rotors that share something drawn. */
type Turn = (turns: readonly RotorTurn[], shutter: Shutter) => void;

/** How far the blades of a rotor in `turn` have given way to their blur, from 0 to 1. */
function blurOf(shape: PropellerShape, { speedRadS }: RotorTurn, shutter: Shutter): number {
  // Solid blades have one angle for the whole picture, so a rolling shutter always takes the blur.
  return shutter.readoutS > 0 ? 1 : blurShare(shape, sweepOf(speedRadS, shutter.openS));
}

/** The rotors' motions, in the order of `rotors`; one that is not known stands still. */
function turnsOf(rotors: readonly RotorShape[], turns: readonly RotorTurn[]): readonly RotorTurn[] {
  return rotors.map(({ index }) => turns[index] ?? { angleRad: 0, speedRadS: 0 });
}

/** Something drawn, and what turns it. */
interface Turning {
  readonly mesh: InstancedMesh;
  readonly turn: Turn;
}

/** The blades of the propellers that turn `spin`; none if there are none. */
function blades(shape: PropellerShape, spin: Spin, base: Color): readonly Turning[] {
  const rotors = shape.rotors.filter((rotor) => rotor.spin === spin);
  if (rotors.length === 0) {
    return [];
  }
  const places = rotors.map(placed);
  const shown = perRotor(rotors, 1);
  const geometry = bladesGeometry(shape, spin).setAttribute(OPACITY, shown);
  const mesh = atRotors(rotors, geometry, bladesMaterial(base), `blades-${spin}`);
  mesh.instanceMatrix.setUsage(DynamicDrawUsage);
  // After the blur, which solid blades would hide where they stand above it.
  mesh.renderOrder = 1;
  const turned = new Matrix4();
  const turn: Turn = (turns, shutter) => {
    turnsOf(rotors, turns).forEach((rotor, place) => {
      const angle = sense(spin) * (rotor.angleRad % (2 * Math.PI));
      const at = rotor.isBare === true ? NOWHERE : places[place];
      turned.makeRotationY(angle).premultiply(at ?? NOWHERE);
      mesh.setMatrixAt(place, turned);
      shown.setX(place, 1 - blurOf(shape, rotor, shutter));
    });
    mesh.instanceMatrix.needsUpdate = true;
    shown.needsUpdate = true;
    mesh.visible = shown.array.some((share) => share > 0);
  };
  return [{ mesh, turn }];
}

/** The blur of all the propellers of one kind. */
function blur(shape: PropellerShape, base: Color, readoutS: Readout): Turning {
  const { rotors } = shape;
  const [motion, shown] = [perRotor(rotors, NUMBERS_OF_A_MOTION), perRotor(rotors, 1)];
  const geometry = blurGeometry(shape).setAttribute(MOTION, motion).setAttribute(OPACITY, shown);
  const mesh = atRotors(rotors, geometry, blurMaterial(shape, base, readoutS), 'blur');
  const spacing = bladeSpacing(shape);
  const turn: Turn = (turns, shutter) => {
    turnsOf(rotors, turns).forEach((rotor, place) => {
      const { angleRad, speedRadS } = rotor;
      const spin = rotors[place]?.spin ?? 'ccw';
      const sweep = sweepOf(speedRadS, shutter.openS);
      motion.setXYZW(place, angleRad % spacing, sweep, speedRadS, sense(spin));
      shown.setX(place, blurOf(shape, rotor, shutter));
    });
    rotors.forEach((rotor, place) => {
      mesh.setMatrixAt(place, home(rotor, turns));
    });
    mesh.instanceMatrix.needsUpdate = true;
    motion.needsUpdate = true;
    shown.needsUpdate = true;
    mesh.visible = shown.array.some((share) => share > 0);
  };
  return { mesh, turn };
}

/** The propellers of one kind, and what turns them for each picture. */
export interface Propellers {
  readonly meshes: readonly InstancedMesh[];
  /** Turns them to `turns`, in the order of the airframe file, as a camera with `shutter` sees. */
  readonly turn: Turn;
}

/** Builds the propellers of `base` color at their rotors, standing still. */
export function buildPropellers(shape: PropellerShape, base: Color): Propellers {
  const readoutS = uniform(0);
  const turning = [
    ...SPINS.flatMap((spin) => blades(shape, spin, base)),
    blur(shape, base, readoutS),
  ];
  const hubs = atRotors(shape.rotors, hubGeometry(shape), plastic(base, ROUGHNESS), 'hubs');
  const turn: Turn = (turns, shutter) => {
    readoutS.value = shutter.readoutS;
    shape.rotors.forEach((rotor, place) => {
      hubs.setMatrixAt(place, home(rotor, turns));
    });
    hubs.instanceMatrix.needsUpdate = true;
    for (const part of turning) {
      part.turn(turns, shutter);
    }
  };
  turn([], { openS: 0, readoutS: 0 });
  return { meshes: [hubs, ...turning.map(({ mesh }) => mesh)], turn };
}

/** The propeller of `rotor`, around its hub and standing still. */
export function loosePropeller(
  shape: PropellerShape,
  rotor: RotorShape,
  base: Color,
): readonly Mesh[] {
  const material = plastic(base, ROUGHNESS);
  const about = placed({ ...rotor, hub: [0, 0, 0] });
  const parts = [bladesGeometry(shape, rotor.spin), hubGeometry(shape)];
  return parts.map((geometry) => new Mesh(geometry.applyMatrix4(about), material));
}
