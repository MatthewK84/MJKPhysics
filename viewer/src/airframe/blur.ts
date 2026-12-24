/**
 * The blur of turning blades, on the graphics card (#37).
 *
 * The blur is a flat ring in the rotor's plane, as opaque at each point as `coverage.ts` says. The
 * picture is taken row by row where the shutter rolls, so each row sees the blades at its own time.
 */
import { BufferGeometry, Float32BufferAttribute, MeshStandardNodeMaterial } from 'three/webgpu';
import type { Color, Node } from 'three/webgpu';
import {
  abs,
  atan,
  attribute,
  clamp,
  dFdx,
  dFdy,
  float,
  floor,
  fract,
  length,
  max,
  min,
  positionGeometry,
  screenCoordinate,
  uniform,
  vec2,
  viewportUV,
} from 'three/tsl';

import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import { QUARTER_CHORD, bladeRings, bladeSpacing, widthAt } from './coverage.ts';
import type { PropellerShape } from './shape.ts';

const SEGMENTS = 96;
/** The blur's opacity grows at most this many times as fast as its share. */
const FASTEST_START = 4;
/** Blades in all directions reflect less sharply than one. */
const ROUGHNESS = 0.6;

/**
 * What the blur of one rotor depends on, an attribute of each instance: the angle its blades have
 * turned to, the angle they sweep while the shutter is open, their speed, and which way they turn
 * seen from above, 1 or -1.
 */
export const MOTION = 'motion';
/** How opaque an instance is, from 0 to 1. */
export const OPACITY = 'shown';

/** How long the camera takes to read the picture from top to bottom, in seconds. */
export type Readout = ReturnType<typeof uniform<'float', number>>;

/** One face of the ring, whose normals point along `up`, 1 or -1. */
function ringFace(propeller: PropellerShape, up: number): BufferGeometry {
  const { radiusM } = propeller;
  const rings = bladeRings(propeller);
  const corners = SEGMENTS + 1;
  // The other way around, the same triangles face down.
  const turn = (up * 2 * Math.PI) / SEGMENTS;
  const around = Array.from({ length: corners }, (_, index) => index * turn);
  const points = rings.flatMap(({ radiusRatio }) =>
    around.flatMap((angle) => [
      radiusRatio * radiusM * Math.cos(angle),
      0,
      -radiusRatio * radiusM * Math.sin(angle),
    ]),
  );
  const normals = rings.flatMap(() => around.flatMap(() => [0, up, 0]));
  const widths = rings.flatMap((station) => around.map(() => widthAt(station, radiusM)));
  const facets = rings.slice(1).flatMap((_, ring) =>
    Array.from({ length: SEGMENTS }, (__, segment) => {
      const [a, b] = [ring * corners + segment, (ring + 1) * corners + segment];
      return [a, b, b + 1, a, b + 1, a + 1];
    }).flat(),
  );
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new Float32BufferAttribute(points, 3));
  geometry.setAttribute('normal', new Float32BufferAttribute(normals, 3));
  geometry.setAttribute('width', new Float32BufferAttribute(widths, 1));
  geometry.setIndex(facets);
  return geometry;
}

/**
 * A flat ring from the root to the tip, with the blade's width at each corner.
 *
 * It has a face each way: three.js would draw a transparent two-sided one twice into shadow maps.
 */
export function blurGeometry(propeller: PropellerShape): BufferGeometry {
  return mergeGeometries([ringFace(propeller, 1), ringFace(propeller, -1)]);
}

/** The angle at the hub that a point of the picture covers, across the blades. */
function pointAngle(place: Node<'vec2'>, radius: Node<'float'>): Node<'float'> {
  const across = vec2(place.y.negate(), place.x).div(radius);
  return abs(across.dot(dFdx(place)))
    .add(abs(across.dot(dFdy(place))))
    .div(radius);
}

/** What share of the time blades cover a point of the picture. */
interface Cover {
  /** Over the sweep: Eq. (BLUR-3). */
  readonly swept: Node<'float'>;
  /** In the middle of it, when the blades are where they are drawn solid: 0 or 1, but for edges. */
  readonly still: Node<'float'>;
}

/** The coverage by blades that have turned `turned` further than the instance says. */
function coverage(propeller: PropellerShape, turned: Node<'float'>): Cover {
  const spacing = bladeSpacing(propeller);
  const motion = attribute<'vec4'>(MOTION, 'vec4');
  const place = vec2(positionGeometry.x, positionGeometry.z);
  const radius = length(place);
  const width = min(attribute<'float'>('width', 'float').div(radius), spacing);
  const ahead = atan(place.y.negate(), place.x).mul(motion.w).sub(motion.x).sub(turned);
  const away = ahead.add(width.mul(0.5 - QUARTER_CHORD));
  const nearest = away.sub(floor(away.div(spacing).add(0.5)).mul(spacing));
  const over = (sweep: Node<'float'>): Node<'float'> => {
    const reach = sweep.add(width).mul(0.5);
    const covered = (turn: number): Node<'float'> =>
      clamp(reach.sub(abs(nearest.add(turn))), 0, min(sweep, width));
    return covered(-spacing).add(covered(0)).add(covered(spacing)).div(sweep);
  };
  // An edge is never sharper than a point of the picture, or it would flicker.
  const sharpest = clamp(pointAngle(place, radius), 1e-6, spacing);
  return { swept: over(clamp(motion.y, sharpest, spacing)), still: over(sharpest) };
}

/**
 * How opaque the blur is while it is `shown` and the solid blades are the rest of it: Eq. (BLUR-4).
 *
 * Two half transparent layers let through a quarter of the light, not half. This is what the blur
 * needs for the two together to pass from one to the other evenly.
 */
function beside({ swept, still }: Cover, shown: Node<'float'>): Node<'float'> {
  const left = float(1).sub(still.mul(float(1).sub(shown)));
  const exact = swept.mul(shown).div(max(left, 1e-4));
  // A solid blade's edge is not quite where the flat one's is, so the blur has to start from nothing.
  return min(exact, shown.mul(FASTEST_START));
}

/**
 * True for a share `opacity` of the points of a shadow map, evenly spread: J. Jimenez's noise for
 * shadow filters ("Next Generation Post Processing in Call of Duty," SIGGRAPH 2014 course).
 */
export function dotted(opacity: Node<'float'>): Node<'bool'> {
  const noise = fract(fract(screenCoordinate.xy.dot(vec2(0.06711056, 0.00583715))).mul(52.9829189));
  return noise.lessThan(opacity);
}

/** The blur of blades of `base` color. */
export function blurMaterial(
  propeller: PropellerShape,
  base: Color,
  readoutS: Readout,
): MeshStandardNodeMaterial {
  const shown = attribute<'float'>(OPACITY, 'float');
  const speed = attribute<'vec4'>(MOTION, 'vec4').z;
  // The middle row is taken at the moment shown.
  const rowS = viewportUV.y.sub(0.5).mul(readoutS);
  const material = new MeshStandardNodeMaterial({
    color: base,
    roughness: ROUGHNESS,
    transparent: true,
    depthWrite: false,
  });
  material.opacityNode = beside(coverage(propeller, speed.mul(rowS)), shown);
  material.maskShadowNode = dotted(coverage(propeller, float(0)).swept.mul(shown));
  return material;
}
