/** The parts of a picture that are made from the drawn scene: shade in corners, smooth edges, glare (#66). */
import { ao } from 'three/addons/tsl/display/GTAONode.js';
import { bloom } from 'three/addons/tsl/display/BloomNode.js';
import { traa } from 'three/addons/tsl/display/TRAANode.js';
import { TextureNode } from 'three/webgpu';
import type { Node, PerspectiveCamera, Scene } from 'three/webgpu';
import { builtinAOContext, mix, mrt, normalView, pass, screenUV, velocity } from 'three/tsl';

import type { Quality } from '../quality/tiers.ts';
import { seeThrough } from './see-through.ts';

/** Things nearer than this keep the sky's light from each other, in meters: about a small aircraft. */
const OCCLUSION_REACH_M = 0.4;
/** The shade is soft, so it is found for every second point across and down. */
const OCCLUSION_RESOLUTION = 0.5;
/** The share of the light that a good lens spreads over the whole picture instead of its place. */
const GLARE = 0.03;
/** three.js adds up five blurred pictures with these weights. */
const GLARE_WEIGHTS = 1 + 0.8 + 0.6 + 0.4 + 0.2;
/** Samples of each point's edges, where one picture alone has to smooth them. */
const EDGE_SAMPLES = 4;

/** Two neighbors this far apart, in meters away from the camera, have an edge between them. */
const EDGE_M = 6;
/** What was hidden in the picture before, by something this much nearer, has no past to smooth it with. */
const UNCOVERED_M = 3;

/** The part of a level of quality that is about effects. */
export type Effects = Pick<Quality, 'edges' | 'occlusionSamples' | 'glare'>;

/** What the type declarations of three.js have for `velocity` lacks a node's own functions. */
function isNode(value: object): value is Node<'vec2'> {
  return 'isNode' in value;
}

/** How far each point has moved since the picture before. */
function motion(): Node<'vec2'> {
  const node: object = velocity;
  if (!isNode(node)) {
    throw new TypeError('the velocity of three.js is no longer a node');
  }
  return node;
}

/** What is drawn: the scene as `camera` sees it, with this many points for each of the canvas's. */
export interface Shot {
  readonly scene: Scene;
  readonly camera: PerspectiveCamera;
  /** A copy of `camera`, which smoothing never shifts by a part of a point. */
  readonly steady: PerspectiveCamera;
  readonly pointRatio: number;
}

/**
 * A picture in linear light to look up at a place, from 0 to 1 across and up. With `pointRatio` 1 the place
 * has to be the one that is being drawn.
 */
export type Lookup = (place: Node<'vec2'>) => Node<'vec3'>;

/** One drawing of the scene. */
type Drawing = ReturnType<typeof pass>;

/** The scene's depth, directions and motion, without its color. */
function outlineOf({ scene, camera, pointRatio }: Shot): Drawing {
  const outline: Drawing = pass(scene, camera, { samples: 0 });
  outline.name = 'Outline';
  outline.transparent = false;
  outline.setResolutionScale(pointRatio);
  outline.setMRT(mrt({ output: normalView, velocity: motion() }));
  return outline;
}

/** How much of the sky's light reaches each point past what stands close to it, from 0 to 1. */
function skyShare(outline: Drawing, samples: number, usesHistory: boolean): Node<'float'> {
  const occlusion = ao(outline.getTextureNode('depth'), outline.getTextureNode(), outline.camera);
  occlusion.resolutionScale = OCCLUSION_RESOLUTION;
  occlusion.radius.value = OCCLUSION_REACH_M;
  occlusion.samples.value = samples;
  occlusion.useTemporalFiltering = usesHistory;
  return occlusion.getTextureNode().sample(screenUV).r;
}

/** The scene in color, without what is transparent if that is drawn by itself. */
function colorsOf(
  { scene, camera, pointRatio }: Shot,
  samples: number,
  transparent: boolean,
  share: Node<'float'> | undefined,
): TextureNode {
  const colors = pass(scene, camera, { samples });
  colors.name = 'Scene';
  colors.transparent = transparent;
  colors.setResolutionScale(pointRatio);
  colors.contextNode = share === undefined ? null : builtinAOContext(share);
  return colors.getTextureNode();
}

/** What is solid with its edges smoothed by the pictures before, and over it what is transparent. */
function steadied(
  { scene, camera, steady }: Shot,
  solid: TextureNode,
  outline: Drawing,
): Node<'vec4'> {
  const [depth, moved] = [outline.getTextureNode('depth'), outline.getTextureNode('velocity')];
  const smooth = traa(solid, depth, moved, outline.camera);
  const { far } = camera;
  [smooth.edgeDepthDiff, smooth.depthThreshold] = [EDGE_M / far, UNCOVERED_M / far];
  const over = seeThrough(scene, steady, depth, EDGE_SAMPLES);
  return smooth.mul(over.a.oneMinus()).add(over);
}

/** What three.js's bloom has, under another name than its type declarations say. */
interface Blur {
  readonly getTextureNode: () => TextureNode;
}

function isBlur(node: object): node is Blur {
  return 'getTextureNode' in node;
}

/** `picture` with the share of its light that the lens spreads. The blur is made from `source`. */
function withGlare(picture: Lookup, source: Node<'vec4'>): Lookup {
  const blur = bloom(source, 1 / GLARE_WEIGHTS);
  if (!isBlur(blur)) {
    throw new TypeError('the bloom of three.js is no longer a picture');
  }
  return (place) => mix(picture(place), blur.getTextureNode().sample(place).rgb, GLARE);
}

/** `shot` without glare: as the drawing itself, or as the sum of several. */
function withoutGlare(
  shot: Shot,
  { edges, occlusionSamples }: Effects,
): TextureNode | Node<'vec4'> {
  // Earlier pictures can only be used where they have the canvas's own points.
  const usesHistory = edges === 'history' && shot.pointRatio === 1;
  const samples = edges === 'rough' || usesHistory ? 0 : EDGE_SAMPLES;
  if (!usesHistory && occlusionSamples === 0) {
    return colorsOf(shot, samples, true, undefined);
  }
  const outline = outlineOf(shot);
  const share = occlusionSamples > 0 ? skyShare(outline, occlusionSamples, usesHistory) : undefined;
  const colors = colorsOf(shot, samples, !usesHistory, share);
  return usesHistory ? steadied(shot, colors, outline) : colors;
}

/** Draws `shot` with the effects of `quality`, as a picture to look up. */
export function drawn(shot: Shot, quality: Effects): Lookup {
  const whole = withoutGlare(shot, quality);
  const picture: Lookup = (place) =>
    whole instanceof TextureNode ? whole.sample(place).rgb : whole.rgb;
  return quality.glare ? withGlare(picture, whole) : picture;
}
