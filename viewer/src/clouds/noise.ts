/**
 * Two blocks of noise that clouds are cut from, drawn by the graphics card when the page starts (#65). Each
 * goes on without a seam on its other side, so it can be laid side by side over the whole sky.
 */
import {
  Fn,
  Loop,
  dot,
  float,
  floor,
  fract,
  hash,
  length,
  min,
  mix,
  mod,
  screenUV,
  uniform,
  vec3,
  vec4,
} from 'three/tsl';
import {
  Data3DTexture,
  LinearFilter,
  MeshBasicNodeMaterial,
  QuadMesh,
  RenderTarget3D,
  RepeatWrapping,
} from 'three/webgpu';
import type { Node, Texture, WebGPURenderer } from 'three/webgpu';

type Float = Node<'float'>;
type Vec3 = Node<'vec3'>;

/** Points along each side of the blocks. */
const SHAPE_POINTS = 64;
const DETAIL_POINTS = 32;
/** Corners of a cube. */
const CORNERS = 8;
/** Cells around one, with itself. */
const NEIGHBORS = 27;

/** Three numbers from 0 to 1 for a corner of a grid that begins again after `cells`. */
function lotOf(corner: Vec3, cells: Float): Vec3 {
  const { x, y, z } = mod(corner.add(cells), cells);
  // As many places as the finest grid has, and each octave has its own.
  const place = x.add(y.mul(32)).add(z.mul(1024)).add(cells.mul(65_536));
  return vec3(hash(place), hash(place.add(0.25)), hash(place.add(0.5)));
}

/** K. Perlin's noise around 0, from a slope at each corner, for a place in cells of a grid that begins again after `cells`. */
const slopeNoise = Fn(([place, cells]: [Vec3, Float]): Float => {
  const corner = floor(place).toVar();
  const within = fract(place).toVar();
  const eased = within
    .mul(within)
    .mul(within)
    .mul(within.mul(within.mul(6).sub(15)).add(10))
    .toVar();
  const sum = float(0).toVar();
  Loop(CORNERS, ({ i }) => {
    const index = float(i);
    const step = vec3(mod(index, 2), mod(floor(index.div(2)), 2), floor(index.div(4))).toVar();
    const slope = lotOf(corner.add(step), cells).mul(2).sub(1);
    const share = mix(vec3(1).sub(eased), eased, step);
    sum.addAssign(dot(slope, within.sub(step)).mul(share.x).mul(share.y).mul(share.z));
  });
  return sum;
});

/** S. Worley's cells: 1 at a cell's own point, falling to 0 a cell away from it. */
const cellNoise = Fn(([place, cells]: [Vec3, Float]): Float => {
  const corner = floor(place).toVar();
  const within = fract(place).toVar();
  const nearest = float(1).toVar();
  Loop(NEIGHBORS, ({ i }) => {
    const index = float(i);
    const step = vec3(mod(index, 3), mod(floor(index.div(3)), 3), floor(index.div(9)))
      .sub(1)
      .toVar();
    const own = step.add(lotOf(corner.add(step), cells));
    nearest.assign(min(nearest, length(own.sub(within))));
  });
  return nearest.oneMinus();
});

/** Noise in finer and finer grids, each with half as much of a say, for a `place` from 0 to 1. */
function octaves(
  noise: (place: Vec3, cells: Float) => Float,
  place: Vec3,
  grids: readonly number[],
): Float {
  const parts = grids.map((cells, index) => ({
    value: noise(place.mul(cells), float(cells)),
    say: 0.5 ** index,
  }));
  const says = parts.reduce((sum, { say }) => sum + say, 0);
  return parts.reduce<Float>((sum, { value, say }) => sum.add(value.mul(say / says)), float(0));
}

/** `value` from `low` to 1 spread over 0 to 1. */
function spread(value: Float, low: Float): Float {
  return value.sub(low).div(low.oneMinus());
}

/** Billows for the shape of clouds, and smooth hills for where they are. */
function shapeAt(place: Vec3): Node<'vec4'> {
  const smooth = octaves(slopeNoise, place, [4, 8, 16]).mul(0.9).add(0.5);
  const round = octaves(cellNoise, place, [4, 8, 16]);
  // Round where cells are, and connected as smooth noise is: A. Schneider's Perlin-Worley noise.
  const billows = spread(smooth.max(0), round.sub(1)).clamp(0, 1);
  const hills = octaves(slopeNoise, place.add(0.5), [6, 12, 24]).mul(0.9).add(0.5);
  return vec4(billows, hills.clamp(0, 1), round, 1);
}

/** Small billows that are cut out of the rims. */
function detailAt(place: Vec3): Node<'vec4'> {
  return vec4(vec3(octaves(cellNoise, place, [3, 6, 12])), 1);
}

/** Draws a block, one slice after the other. */
function block(
  renderer: WebGPURenderer,
  points: number,
  valueAt: (place: Vec3) => Node<'vec4'>,
): Texture {
  const target = new RenderTarget3D(points, points, points, {
    minFilter: LinearFilter,
    magFilter: LinearFilter,
    depthBuffer: false,
  });
  const { texture } = target;
  if (!(texture instanceof Data3DTexture)) {
    throw new TypeError('a block of three.js is no longer a 3D texture');
  }
  [texture.wrapS, texture.wrapT, texture.wrapR] = [RepeatWrapping, RepeatWrapping, RepeatWrapping];
  const depth = uniform(0);
  const material = new MeshBasicNodeMaterial();
  material.fragmentNode = valueAt(vec3(screenUV, depth));
  const quad = new QuadMesh(material);
  for (let slice = 0; slice < points; slice += 1) {
    depth.value = (slice + 0.5) / points;
    renderer.setRenderTarget(target, slice);
    quad.render(renderer);
  }
  material.dispose();
  return texture;
}

/** The noise that clouds are made of. */
export interface CloudNoise {
  /** Red: billows. Green: where clouds are. */
  readonly shape: Texture;
  readonly detail: Texture;
}

export function cloudNoise(renderer: WebGPURenderer): CloudNoise {
  const before = renderer.getRenderTarget();
  const noise = {
    shape: block(renderer, SHAPE_POINTS, shapeAt),
    detail: block(renderer, DETAIL_POINTS, detailAt),
  };
  renderer.setRenderTarget(before);
  return noise;
}
