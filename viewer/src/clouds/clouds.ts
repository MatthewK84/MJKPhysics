/**
 * Draws the clouds into a small picture of their own, which the sky shows (#65).
 *
 * A picture has only so many steps through the clouds, and begins each line of sight a little later than the
 * one beside it. Neighbors, and with `isSteadied` the pictures before, then make up for what each of them missed.
 */
import {
  Fn,
  clamp,
  dot,
  float,
  fract,
  max,
  min,
  mix,
  normalize,
  screenCoordinate,
  screenUV,
  select,
  texture,
  uniform,
  vec2,
  vec3,
  vec4,
} from 'three/tsl';
import {
  HalfFloatType,
  LinearFilter,
  Matrix4,
  MeshBasicNodeMaterial,
  QuadMesh,
  RenderTarget,
  Vector2,
  Vector3,
} from 'three/webgpu';
import type { Node, PerspectiveCamera, WebGPURenderer } from 'three/webgpu';

import type { MapVector } from '../downwash/wash.ts';
import type { RenderVector } from '../frames.ts';
import type { ClearSky } from '../sky/clear-sky.ts';
import { BASE_M, DEPTH_M } from './cover.ts';
import type { CloudName } from './cover.ts';
import { CloudField } from './field.ts';
import { CloudLight } from './march.ts';
import { cloudNoise } from './noise.ts';

type Vec2 = Node<'vec2'>;
type Vec4 = Node<'vec4'>;

/** How much work goes into clouds. */
export interface CloudQuality {
  /** Points of the picture for each of the clouds' own, across and down. */
  readonly coarseness: number;
  readonly steps: number;
  /** Whether pictures from before help. */
  readonly isSteadied: boolean;
}

/** How much of a steadied picture is new. */
const NEW = 0.1;
/** The golden ratio's part behind its point: each picture begins as far as can be from those before. */
const APART = 0.618034;
/** Clouds are kept track of as if all were at this height, in meters. */
const MIDDLE_M = BASE_M + 0.3 * DEPTH_M;

function smallPicture(): RenderTarget {
  return new RenderTarget(1, 1, {
    type: HalfFloatType,
    minFilter: LinearFilter,
    magFilter: LinearFilter,
    depthBuffer: false,
  });
}

export class Clouds {
  /** What the sky shows: the clouds' light, and the share of the sky that shows through. */
  readonly picture: Vec4;
  readonly field: CloudField;
  readonly #light: CloudLight;
  readonly #quality: CloudQuality;
  readonly #renderer: WebGPURenderer;
  /** The new picture, and the two that take turns as the steadied one and the one before. */
  readonly #raw = smallPicture();
  #shown = smallPicture();
  #before = smallPicture();
  readonly #shownNode = texture(this.#shown.texture);
  readonly #beforeNode = texture(this.#before.texture);
  readonly #march: QuadMesh;
  readonly #steady: QuadMesh;
  /** The camera: where it is, and what is at the right edge, the top edge and the middle of its picture. */
  readonly #eye = uniform(new Vector3());
  readonly #right = uniform(new Vector3());
  readonly #up = uniform(new Vector3());
  readonly #ahead = uniform(new Vector3());
  /** Where a place was in the picture before, and how far the clouds have gone since. */
  readonly #lastView = uniform(new Matrix4());
  readonly #moved = uniform(new Vector2());
  readonly #kept = uniform(0);
  readonly #early = uniform(0);
  /** The distance between two points of the picture, as a share of it. */
  readonly #point = uniform(new Vector2());
  readonly #size = new Vector2();
  #clouds: CloudName = 'none';
  /** What the shown picture has. */
  #drawn: CloudName | undefined;
  #driftM: MapVector = [0, 0];
  #drawnDriftM: MapVector = [0, 0];

  /** `hazeToward` is the color of the horizon in a direction. */
  constructor(
    renderer: WebGPURenderer,
    quality: CloudQuality,
    hazeToward: (away: Node<'vec3'>) => Node<'vec3'>,
  ) {
    this.#renderer = renderer;
    this.#quality = quality;
    this.field = new CloudField(cloudNoise(renderer));
    this.#light = new CloudLight(this.field);
    const march = new MeshBasicNodeMaterial();
    march.fragmentNode = this.#marched(hazeToward);
    this.#march = new QuadMesh(march);
    const steady = new MeshBasicNodeMaterial();
    steady.fragmentNode = this.#steadied();
    this.#steady = new QuadMesh(steady);
    this.picture = this.#shownNode.sample(screenUV);
  }

  /** Has other clouds in the sky, lit by `sky` with the sun in the direction `sun`. */
  show(clouds: CloudName, sky: ClearSky, sun: RenderVector): void {
    this.#clouds = clouds;
    this.#light.show(sky, sun);
    this.field.show(this.#renderer, clouds, sun);
    this.#kept.value = 0;
  }

  /** Puts the clouds where a wind has carried them that went so far north and east, in meters. */
  drift(driftM: MapVector): void {
    this.#driftM = driftM;
    this.field.drift(driftM);
  }

  /** Draws what `camera` sees of them, which has to be done before each picture. */
  look(camera: PerspectiveCamera): void {
    const renderer = this.#renderer;
    const isFit = !this.#fit();
    if (isFit && this.#clouds === 'none' && this.#drawn === 'none') {
      return;
    }
    this.#drawn = this.#clouds;
    this.#aim(camera);
    const target = renderer.getRenderTarget();
    renderer.setRenderTarget(this.#raw);
    this.#march.render(renderer);
    [this.#shown, this.#before] = [this.#before, this.#shown];
    this.#shownNode.value = this.#shown.texture;
    this.#beforeNode.value = this.#before.texture;
    renderer.setRenderTarget(this.#shown);
    this.#steady.render(renderer);
    renderer.setRenderTarget(target);
    this.#remember(camera);
  }

  /** Fits the pictures to the canvas. Says whether that changed them. */
  #fit(): boolean {
    this.#renderer.getDrawingBufferSize(this.#size).divideScalar(this.#quality.coarseness).ceil();
    const { x, y } = this.#size;
    if (this.#raw.width === x && this.#raw.height === y) {
      return false;
    }
    for (const picture of [this.#raw, this.#shown, this.#before]) {
      picture.setSize(x, y);
    }
    this.#point.value.set(1 / x, 1 / y);
    this.#kept.value = 0;
    return true;
  }

  #aim(camera: PerspectiveCamera): void {
    camera.updateMatrixWorld();
    const high = Math.tan((camera.getEffectiveFOV() * Math.PI) / 360);
    const [right, up, back] = [new Vector3(), new Vector3(), new Vector3()];
    camera.matrixWorld.extractBasis(right, up, back);
    this.#eye.value.setFromMatrixPosition(camera.matrixWorld);
    this.#right.value.copy(right.multiplyScalar(high * camera.aspect));
    this.#up.value.copy(up.multiplyScalar(high));
    this.#ahead.value.copy(back.negate());
    const [[north, east], [lastNorth, lastEast]] = [this.#driftM, this.#drawnDriftM];
    this.#moved.value.set(east - lastEast, lastNorth - north);
  }

  /** Keeps what the next picture needs of this one. */
  #remember(camera: PerspectiveCamera): void {
    this.#lastView.value.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    this.#drawnDriftM = this.#driftM;
    if (this.#quality.isSteadied) {
      this.#kept.value = 1 - NEW;
      this.#early.value = (this.#early.value + APART) % 1;
    }
  }

  /** The direction of a point of the picture. */
  #toward(at: Vec2): Node<'vec3'> {
    const right = vec3(this.#right).mul(at.x.mul(2).sub(1));
    const up = vec3(this.#up).mul(at.y.mul(-2).add(1));
    return normalize(vec3(this.#ahead).add(right).add(up));
  }

  #marched(hazeToward: (away: Node<'vec3'>) => Node<'vec3'>): Vec4 {
    const away = this.#toward(screenUV).toVar();
    // J. Jimenez's interleaved noise, which any few neighbors together spread evenly.
    const own = fract(
      fract(dot(screenCoordinate.xy, vec2(0.06711056, 0.00583715))).mul(52.9829189),
    );
    const early = fract(own.add(this.#early));
    return this.#light.seen(vec3(this.#eye), away, hazeToward(away), early, this.#quality.steps);
  }

  /** The mean of the neighbors, and of what was there before as far as they allow. */
  #steadied(): Vec4 {
    return Fn((): Vec4 => {
      const raw = texture(this.#raw.texture);
      const around = [-1, 0, 1].flatMap((down) =>
        [-1, 0, 1].map((right) =>
          raw.sample(screenUV.add(vec2(this.#point).mul(vec2(right, down)))).toVar(),
        ),
      );
      const first = around[4] ?? vec4(0, 0, 0, 1);
      const [least, most, sum] = [first.toVar(), first.toVar(), vec4(0).toVar()];
      for (const own of around) {
        least.assign(min(least, own));
        most.assign(max(most, own));
        sum.addAssign(own.div(around.length));
      }
      const { at, isThere } = this.#wasAt();
      const past = clamp(this.#beforeNode.sample(at), least, most);
      // With pictures from before, neighbors are not needed, and rims stay sharp.
      const kept = isThere.mul(this.#kept).toVar();
      return mix(select(kept.greaterThan(0), first, sum), past, kept);
    })();
  }

  /** Where the clouds of this point were in the picture before, and 1 if they were in it. */
  #wasAt(): { readonly at: Vec2; readonly isThere: Node<'float'> } {
    const away = this.#toward(screenUV);
    const farM = max(float(MIDDLE_M).sub(this.#eye.y), 1).div(max(away.y, 0.01));
    const place = vec3(this.#eye).add(away.mul(farM));
    const was = place.sub(vec3(this.#moved.x, 0, this.#moved.y));
    const seen = this.#lastView.mul(vec4(was, 1)).toVar();
    const at = seen.xy.div(seen.w).mul(vec2(0.5, -0.5)).add(0.5).toVar();
    const inside = at.sub(0.5).abs();
    const isThere = max(inside.x, inside.y).lessThan(0.5).and(seen.w.greaterThan(0));
    return { at, isThere: isThere.select(1, 0) };
  }
}
