/** Draws what moves on its own beside the vehicle (#83): a load on its rope, and parts that came off. */
import {
  CylinderGeometry,
  Group,
  InstancedMesh,
  Matrix4,
  Mesh,
  Quaternion,
  SphereGeometry,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';

import { batteryParts } from '../airframe/detail/battery.ts';
import { fittingsMaterial } from '../airframe/detail/finish.ts';
import { finishesOf, mergedParts } from '../airframe/detail/parts.ts';
import { plastic } from '../airframe/materials.ts';
import type { AirframeColors } from '../airframe/materials.ts';
import { loosePropeller } from '../airframe/propeller.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { block } from '../airframe/solids.ts';
import { toRenderAttitude, toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { Loose, Placement } from '../interpolate.ts';
import { PIECES, ropeCurve } from './rope.ts';
import type { SceneryShape } from './shape.ts';
import type { GroundHeight } from '../terrain/land.ts';

export interface LooseColors {
  readonly rope: Color;
  readonly load: Color;
  /** The vehicle's, for the parts that come off it. */
  readonly vehicle: AirframeColors;
}

/** What moves on its own. */
export interface LooseThings {
  readonly group: Group;
  /** Puts everything where `loose` has it, and hides what is not there. */
  readonly show: (loose: Loose) => void;
}

const ROPE_RADIUS_M = 0.004;
const ROPE_SIDES = 8;
/** A load without a size is drawn as a ball of this radius. */
const POINT_RADIUS_M = 0.05;
const BALL_SEGMENTS = 24;
const UP = new Vector3(0, 1, 0);

/** Something that is put where it is, or hidden while it is not there. */
interface Movable {
  readonly group: Group;
  readonly put: (place: Placement | undefined) => void;
}

/** A movable called `name` made of `parts`. */
function movable(name: string, parts: readonly Mesh[]): Movable {
  const group = new Group();
  group.name = name;
  group.visible = false;
  for (const mesh of parts) {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
  }
  const put = (place: Placement | undefined): void => {
    group.visible = place !== undefined;
    if (place !== undefined) {
      group.position.set(...toRenderPosition(place.position));
      group.quaternion.set(...toRenderAttitude(place.attitude));
    }
  };
  return { group, put };
}

/** The rod of length 1 stretched from `from` to `to`. */
function piece(from: NedVector, to: NedVector): Matrix4 {
  const start = new Vector3(...toRenderPosition(from));
  const along = new Vector3(...toRenderPosition(to)).sub(start);
  const length = along.length();
  const turn = new Quaternion().setFromUnitVectors(UP, along.clone().normalize());
  const middle = start.addScaledVector(along, 0.5);
  return new Matrix4().compose(middle, turn, new Vector3(1, length, 1));
}

/** The rope, and what draws it between its ends. */
interface Rope {
  readonly mesh: InstancedMesh;
  readonly draw: (ends: Loose['rope']) => void;
}

/** A rope of rods, which are nowhere near the place that three.js would look for them at. */
function buildRope({ ropeM = 0 }: SceneryShape, heightM: GroundHeight, base: Color): Rope {
  const rod = new CylinderGeometry(ROPE_RADIUS_M, ROPE_RADIUS_M, 1, ROPE_SIDES);
  const mesh = new InstancedMesh(rod, plastic(base, 0.9), PIECES);
  mesh.name = 'rope';
  mesh.frustumCulled = false;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  const draw = (ends: Loose['rope']): void => {
    mesh.visible = ends !== undefined;
    if (ends === undefined) {
      return;
    }
    const points = ropeCurve(ends, ropeM, heightM);
    points.slice(1).forEach((to, index) => {
      mesh.setMatrixAt(index, piece(points[index] ?? to, to));
    });
    mesh.instanceMatrix.needsUpdate = true;
  };
  draw(undefined);
  return { mesh, draw };
}

function loadGeometry({ load }: SceneryShape): BufferGeometry {
  return load === undefined
    ? new SphereGeometry(POINT_RADIUS_M, BALL_SEGMENTS, BALL_SEGMENTS)
    : block({ center: [0, 0, 0], size: load });
}

/** A part that can come off, and its place in `Loose.parts`: −1 is the last. */
interface LoosePart {
  readonly part: Movable;
  readonly place: number;
}

/** The propellers and the battery, for as many as the vehicle has. */
function looseParts(
  { propellers }: AirframeShape,
  { battery }: SceneryShape,
  colors: AirframeColors,
): readonly LoosePart[] {
  const blades = propellers.flatMap((kind) =>
    kind.rotors.map((rotor): LoosePart => {
      const name = `loose-propeller-${String(rotor.index)}`;
      const part = movable(name, loosePropeller(kind, rotor, colors.propeller));
      return { part, place: rotor.index };
    }),
  );
  if (battery === undefined) {
    return blades;
  }
  const whole = batteryParts({ center: [0, 0, 0], size: battery }, finishesOf(colors));
  const material = fittingsMaterial();
  const meshes = Array.from(mergedParts(whole).values(), (own) => new Mesh(own, material));
  return [...blades, { part: movable('loose-battery', meshes), place: -1 }];
}

/**
 * Builds the load, its rope, and the parts of the vehicle of `shape` that can come off, over ground of the
 * height that `heightM` gives.
 */
export function buildLoose(
  shape: AirframeShape,
  scenery: SceneryShape,
  colors: LooseColors,
  heightM: GroundHeight,
): LooseThings {
  const rope = buildRope(scenery, heightM, colors.rope);
  const load = movable('load', [new Mesh(loadGeometry(scenery), plastic(colors.load, 0.8))]);
  const parts = looseParts(shape, scenery, colors.vehicle);
  const group = new Group();
  group.add(rope.mesh, load.group, ...parts.map(({ part }) => part.group));
  return {
    group,
    show: (loose): void => {
      rope.draw(loose.rope);
      load.put(loose.load);
      for (const { part, place } of parts) {
        part.put(loose.parts.at(place));
      }
    },
  };
}
