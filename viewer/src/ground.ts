/**
 * The ground, generated in code: grass, a concrete apron with a helipad at the start, and a runway
 * 40 m to the east. One flat surface at height 0 whose color depends on the place, so no two
 * surfaces compete for the same height.
 *
 * The apron's joints are 1 m apart, along north and east through the start, to judge distances by.
 */
import {
  abs,
  clamp,
  float,
  floor,
  fract,
  fwidth,
  length,
  max,
  min,
  mix,
  mx_cell_noise_float,
  mx_noise_float,
  positionWorld,
  vec2,
  vec3,
} from 'three/tsl';
import { Mesh, MeshStandardNodeMaterial, PlaneGeometry } from 'three/webgpu';
import type { Color, Node } from 'three/webgpu';

/** The colors of the ground's surfaces in full light. */
export interface GroundColors {
  readonly grass: Color;
  readonly concrete: Color;
  readonly asphalt: Color;
  readonly paint: Color;
}

type Float = Node<'float'>;
type Vec3 = Node<'vec3'>;

/** From the start to the ground's edge, in meters: beyond the horizon for a camera this low. */
const REACH_M = 4000;
/**
 * The ground is made of squares of this size, in meters. In a single one, a graphics driver has
 * too few digits for the places near the camera, and the pattern slides by up to 0.2 m.
 */
const SQUARE_M = 100;
/** From the start to the apron's edges, in meters. */
export const APRON_M = 15;
const JOINT_WIDTH_M = 0.02;

const PAD_RADIUS_M = 3;
const PAINT_WIDTH_M = 0.3;
/** The H of the helipad. */
const LETTER = { height: 3, width: 1.8, stroke: 0.4 } as const;

/** The runway, along north. */
const RUNWAY = { east: 40, width: 18, length: 400 } as const;
const DASH = { length: 12, gap: 8, width: 0.45 } as const;
const EDGE_LINE_M = 0.45;
const THRESHOLD = { stripes: 8, length: 12 } as const;

/** Meters north and east of the start. */
const north: Float = positionWorld.z.negate();
const east: Float = positionWorld.x;
/** How much ground one point of the picture covers, in meters. */
const pointNorth: Float = max(fwidth(north), 1e-4);
const pointEast: Float = max(fwidth(east), 1e-4);

/**
 * The share of a picture point, `point` meters wide and `offset` from a band's middle, that the
 * band of half-width `half` covers. Exact shares keep thin lines steady as the camera moves.
 */
function band(offset: Float, half: number, point: Float): Float {
  const from = max(offset.sub(point.mul(0.5)), -half);
  const to = min(offset.add(point.mul(0.5)), half);
  return clamp(to.sub(from).div(point), 0, 1);
}

/** A rectangle around a place `n` meters north and `e` east. */
function rectangle(n: number, e: number, height: number, width: number): Float {
  return band(north.sub(n), height / 2, pointNorth).mul(band(east.sub(e), width / 2, pointEast));
}

/** Meters from the nearest of the places `period` meters apart, starting at 0. */
function fromNearest(place: Float, period: number): Float {
  return abs(fract(place.div(period).add(0.5)).sub(0.5)).mul(period);
}

/** The helipad's circle and its H. */
function padPaint(): Float {
  const radius = length(vec2(north, east));
  const ring = band(radius.sub(PAD_RADIUS_M), PAINT_WIDTH_M / 2, max(fwidth(radius), 1e-4));
  const { height, width, stroke } = LETTER;
  const leg = band(abs(east).sub((width - stroke) / 2), stroke / 2, pointEast).mul(
    band(north, height / 2, pointNorth),
  );
  return max(max(ring, leg), rectangle(0, 0, stroke, width));
}

/** The runway's edge lines, dashed middle line and threshold stripes. */
function runwayPaint(): Float {
  const across = east.sub(RUNWAY.east);
  const alongRunway = band(north, RUNWAY.length / 2, pointNorth);
  const edges = band(abs(across).sub(RUNWAY.width / 2 - 1), EDGE_LINE_M / 2, pointEast);
  const thresholdMiddle = RUNWAY.length / 2 - 2 - THRESHOLD.length / 2;
  const dashes = band(fromNearest(north, DASH.length + DASH.gap), DASH.length / 2, pointNorth)
    .mul(band(across, DASH.width / 2, pointEast))
    .mul(band(north, thresholdMiddle - THRESHOLD.length, pointNorth));
  const spacing = (RUNWAY.width - 4) / THRESHOLD.stripes;
  const stripes = band(fromNearest(across.add(spacing / 2), spacing), spacing / 4, pointEast)
    .mul(band(across, (RUNWAY.width - 4) / 2, pointEast))
    .mul(band(abs(north).sub(thresholdMiddle), THRESHOLD.length / 2, pointNorth));
  return max(max(edges, dashes), stripes).mul(alongRunway);
}

/** Uneven brightness around 1, in patches of about `sizeM`, fading out where they get tiny. */
function patches(sizeM: number, strength: number): Float {
  const visible = clamp(float(sizeM).div(max(pointNorth, pointEast)).sub(1), 0, 1);
  return mx_noise_float(vec3(north, east, 0).div(sizeM))
    .mul(strength)
    .mul(visible)
    .add(1);
}

function grassColor(color: Color): Vec3 {
  return vec3(color.r, color.g, color.b)
    .mul(patches(0.08, 0.45))
    .mul(patches(1.3, 0.1))
    .mul(patches(23, 0.18));
}

/** Concrete slabs 1 m square, each a little lighter or darker than the next. */
function concreteColor(color: Color): Vec3 {
  const slab = mx_cell_noise_float(vec3(floor(north), floor(east), 0));
  const joints = max(
    band(fromNearest(north, 1), JOINT_WIDTH_M / 2, pointNorth),
    band(fromNearest(east, 1), JOINT_WIDTH_M / 2, pointEast),
  );
  return vec3(color.r, color.g, color.b)
    .mul(slab.mul(0.12).add(0.94))
    .mul(patches(0.4, 0.05))
    .mul(joints.mul(-0.6).add(1));
}

/** The ground's color at each place, layer over layer. */
function surfaceColor({ grass, concrete, asphalt, paint }: GroundColors): Vec3 {
  const apron = rectangle(0, 0, 2 * APRON_M, 2 * APRON_M);
  const runway = rectangle(0, RUNWAY.east, RUNWAY.length, RUNWAY.width);
  const asphaltColor = vec3(asphalt.r, asphalt.g, asphalt.b).mul(patches(0.05, 0.25));
  const bare = mix(mix(grassColor(grass), concreteColor(concrete), apron), asphaltColor, runway);
  return mix(bare, vec3(paint.r, paint.g, paint.b), max(padPaint(), runwayPaint()));
}

/** Builds the ground. */
export function buildGround(colors: GroundColors): Mesh {
  const material = new MeshStandardNodeMaterial({ roughness: 0.95 });
  material.colorNode = surfaceColor(colors);
  const [size, squares] = [2 * REACH_M, (2 * REACH_M) / SQUARE_M];
  const ground = new Mesh(new PlaneGeometry(size, size, squares, squares), material);
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  return ground;
}
