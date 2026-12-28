/** What is laid out and painted on the ground: the apron with its helipad, and the runway. */
import { abs, clamp, fract, fwidth, length, max, min, positionWorld, vec2 } from 'three/tsl';
import type { Node } from 'three/webgpu';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;

/** From the start to the apron's edges, in meters. */
export const APRON_M = 15;
const JOINT_WIDTH_M = 0.02;

const PAD_RADIUS_M = 3;
const PAINT_WIDTH_M = 0.3;
/** The H of the helipad. */
const LETTER = { height: 3, width: 1.8, stroke: 0.4 } as const;

/** A shallow pond north of the apron, with an uneven shore. */
export const POND = { north: 28, east: -7, radiusM: 6, unevenM: 1.5 } as const;

/** The runway, along north. */
const RUNWAY = { east: 40, width: 18, length: 400 } as const;
const DASH = { length: 12, gap: 8, width: 0.45 } as const;
const EDGE_LINE_M = 0.45;
const THRESHOLD = { stripes: 8, length: 12 } as const;

/** Meters north and east of the start. */
export const north: Float = positionWorld.z.negate();
export const east: Float = positionWorld.x;
/** How much ground one point of the picture covers, in meters. */
export const pointNorth: Float = max(fwidth(north), 1e-4);
export const pointEast: Float = max(fwidth(east), 1e-4);

/**
 * The share of a picture point, `point` meters wide and `offset` from a band's middle, that the
 * band of half-width `half` covers. Exact shares keep thin lines steady as the camera moves.
 */
export function band(offset: Float, half: number, point: Float): Float {
  const from = max(offset.sub(point.mul(0.5)), -half);
  const to = min(offset.add(point.mul(0.5)), half);
  return clamp(to.sub(from).div(point), 0, 1);
}

/** A rectangle around a place `n` meters north and `e` east. */
export function rectangle(n: number, e: number, height: number, width: number): Float {
  return band(north.sub(n), height / 2, pointNorth).mul(band(east.sub(e), width / 2, pointEast));
}

/** Meters from the nearest of the places `period` meters apart, starting at 0. */
export function fromNearest(place: Float, period: number): Float {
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

/** Where the concrete of the apron is. */
export function apron(): Float {
  return rectangle(0, 0, 2 * APRON_M, 2 * APRON_M);
}

/** Where the asphalt of the runway is. */
export function runway(): Float {
  return rectangle(0, RUNWAY.east, RUNWAY.length, RUNWAY.width);
}

/** The joints between the apron's slabs, which are 1 m square. */
export function joints(): Float {
  return max(
    band(fromNearest(north, 1), JOINT_WIDTH_M / 2, pointNorth),
    band(fromNearest(east, 1), JOINT_WIDTH_M / 2, pointEast),
  );
}

/** Everything painted. */
export function paint(): Float {
  return max(padPaint(), runwayPaint());
}

/** Meters from the middle of the pond's shore to a place `at`, east and north: less than 0 on the water. */
export function besidePond(at: Vec2): Float {
  return length(at.sub(vec2(POND.east, POND.north))).sub(POND.radiusM);
}

/** Meters outside a rectangle around a place `n` meters north and `e` east, 0 within it. */
function outside(
  at: Vec2,
  [n, e]: readonly [number, number],
  height: number,
  width: number,
): Float {
  const past = max(
    vec2(abs(at.y.sub(n)).sub(height / 2), abs(at.x.sub(e)).sub(width / 2)),
    vec2(0, 0),
  );
  return length(past);
}

/** The nearer of `besidePaved` and `besidePond` for a place known to the page: `northM` and `eastM` of the start. */
export function besideM(northM: number, eastM: number): number {
  const past = (n: number, e: number, height: number, width: number): number =>
    Math.hypot(
      Math.max(Math.abs(northM - n) - height / 2, 0),
      Math.max(Math.abs(eastM - e) - width / 2, 0),
    );
  return Math.min(
    past(0, 0, 2 * APRON_M, 2 * APRON_M),
    past(0, RUNWAY.east, RUNWAY.length, RUNWAY.width),
    Math.max(Math.hypot(northM - POND.north, eastM - POND.east) - POND.radiusM, 0),
  );
}

/** Meters from the nearest edge of the apron and the runway, on the grass beside them, `at` east and north. */
export function besidePaved(at: Vec2): Float {
  return min(
    outside(at, [0, 0], 2 * APRON_M, 2 * APRON_M),
    outside(at, [0, RUNWAY.east], RUNWAY.length, RUNWAY.width),
  );
}
