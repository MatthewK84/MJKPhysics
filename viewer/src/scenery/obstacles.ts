/** Draws a scenario's obstacles (#83): one mesh for each kind of solid, as large as what is touched. */
import {
  CapsuleGeometry,
  DoubleSide,
  Group,
  Matrix4,
  Mesh,
  MeshStandardNodeMaterial,
  PlaneGeometry,
  Quaternion,
  SphereGeometry,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';
import {
  abs,
  color,
  float,
  fract,
  fwidth,
  max,
  mix,
  mx_noise_float,
  positionWorld,
  smoothstep,
  uv,
} from 'three/tsl';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import { dotted } from '../airframe/blur.ts';
import { block } from '../airframe/solids.ts';
import { toRenderAttitude, toRenderPosition } from '../frames.ts';
import type { SceneryShape, Solid, SolidKind } from './shape.ts';

/** The color of each kind of solid. */
export type ObstacleColors = Readonly<Record<SolidKind, Color>>;

const KINDS: readonly SolidKind[] = ['building', 'pole', 'trunk', 'crown', 'net'];
const SEGMENTS = 32;
const CAP_SEGMENTS = 8;
const ROUGHNESS = 0.85;
/** The openings of a net, and its threads, in meters. */
const NET = { opening: 0.05, thread: 0.003 } as const;
/** The clumps of a crown's leaves: how many in a meter, and how much they change its color. */
const LEAVES = { perMeter: 4, change: 0.45 } as const;

/** A solid's geometry around the origin, on the screen's axes. */
function geometryOf({ kind, size }: Solid): BufferGeometry {
  const [length, width, height] = size;
  switch (kind) {
    case 'building':
      return block({ center: [0, 0, 0], size });
    case 'pole':
    case 'trunk':
      return new CapsuleGeometry(length / 2, height - length, CAP_SEGMENTS, SEGMENTS);
    case 'crown':
      return new SphereGeometry(length / 2, SEGMENTS, SEGMENTS / 2);
    case 'net':
      // Its width is from west to east, and it is thin from south to north.
      return netGeometry(width, height);
  }
}

/** A net's sheet, whose texture coordinates count its openings. */
function netGeometry(widthM: number, heightM: number): BufferGeometry {
  const geometry = new PlaneGeometry(widthM, heightM);
  const places = geometry.getAttribute('uv');
  for (let corner = 0; corner < places.count; corner += 1) {
    const across = (places.getX(corner) * widthM) / NET.opening;
    places.setXY(corner, across, (places.getY(corner) * heightM) / NET.opening);
  }
  return geometry;
}

/** Threads, which fade to a net's average where they are finer than the screen's points. */
function netMaterial(base: Color): MeshStandardNodeMaterial {
  const share = NET.thread / NET.opening;
  const away = float(0.5).sub(abs(fract(uv()).sub(0.5)));
  const point = fwidth(uv());
  const threads = float(1).sub(smoothstep(share / 2, point.add(share / 2), away));
  const finest = max(point.x, point.y);
  const average = 1 - (1 - share) ** 2;
  const shown = mix(max(threads.x, threads.y), average, smoothstep(0.25, 0.75, finest));
  const material = new MeshStandardNodeMaterial({
    color: base,
    roughness: ROUGHNESS,
    side: DoubleSide,
    transparent: true,
  });
  material.opacityNode = shown;
  material.maskShadowNode = dotted(shown);
  return material;
}

function crownMaterial(base: Color): MeshStandardNodeMaterial {
  const material = new MeshStandardNodeMaterial({ roughness: 1 });
  const clumps = mx_noise_float(positionWorld.mul(LEAVES.perMeter));
  material.colorNode = color(base).mul(clumps.mul(LEAVES.change).add(1));
  return material;
}

function materialOf(kind: SolidKind, base: Color): MeshStandardNodeMaterial {
  switch (kind) {
    case 'net':
      return netMaterial(base);
    case 'crown':
      return crownMaterial(base);
    case 'building':
    case 'pole':
    case 'trunk':
      return new MeshStandardNodeMaterial({ color: base, roughness: ROUGHNESS });
  }
}

function placed(solid: Solid): BufferGeometry {
  const place = new Matrix4().compose(
    new Vector3(...toRenderPosition(solid.center)),
    new Quaternion(...toRenderAttitude(solid.attitude)),
    new Vector3(1, 1, 1),
  );
  return geometryOf(solid).applyMatrix4(place);
}

/** Builds every obstacle of `scenery`. */
export function buildObstacles({ solids }: SceneryShape, colors: ObstacleColors): Group {
  const group = new Group();
  for (const kind of KINDS) {
    const own = solids.filter((solid) => solid.kind === kind).map(placed);
    if (own.length > 0) {
      const mesh = new Mesh(mergeGeometries(own), materialOf(kind, colors[kind]));
      mesh.name = kind;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      group.add(mesh);
    }
  }
  return group;
}
