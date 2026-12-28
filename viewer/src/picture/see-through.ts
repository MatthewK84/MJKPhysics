/**
 * Draws everything transparent into a picture of its own (#66).
 *
 * Smoothing with earlier pictures moves each point to where it was before. What is seen through a
 * turning rotor moves in one way and the rotor in another, so a rotor would leave ghosts. Here it never
 * gets into the pictures that are kept: it is laid over them afterward.
 */
import { AlwaysDepth, Layers, Mesh, NodeMaterial, PlaneGeometry } from 'three/webgpu';
import type { Node, PerspectiveCamera, Scene, TextureNode } from 'three/webgpu';
import { mrt, output, pass, positionGeometry, screenUV, vec4 } from 'three/tsl';

/** The layer of `depthFiller`: no camera sees it but the one for transparent things. */
const FILLER_LAYER = 31;
/** Before everything else that is transparent. */
const FIRST = -1e6;

/**
 * Something that fills the whole picture with the depth of another, and has no color. Transparent
 * things are drawn after it, so what stands in front of them hides them.
 */
function depthFiller(depth: TextureNode): Mesh {
  const material = new NodeMaterial();
  material.vertexNode = vec4(positionGeometry.xy, 0, 1);
  material.depthNode = depth.sample(screenUV).r;
  material.transparent = true;
  material.colorWrite = false;
  material.depthFunc = AlwaysDepth;
  const filler = new Mesh(new PlaneGeometry(2, 2), material);
  filler.layers.set(FILLER_LAYER);
  filler.renderOrder = FIRST;
  filler.frustumCulled = false;
  return filler;
}

/** What to draw it from. */
interface Layer {
  readonly scene: Scene;
  readonly camera: PerspectiveCamera;
  readonly depth: TextureNode;
  readonly samples: number;
  /** Points for each of the canvas's. */
  readonly pointRatio: number;
}

/**
 * What is transparent in `scene` as `camera` sees it, behind the things whose `depth` is given, with
 * edges from `samples` samples. Its color is already weighed with its opacity.
 */
export function seeThrough({ scene, camera, depth, samples, pointRatio }: Layer): Node<'vec4'> {
  scene.add(depthFiller(depth));
  const layer = pass(scene, camera, { samples });
  layer.name = 'Transparent';
  layer.opaque = false;
  layer.setResolutionScale(pointRatio);
  const seen = new Layers();
  seen.enable(FILLER_LAYER);
  layer.setLayers(seen);
  return layer.setMRT(mrt({ output }).setClearColor('output', 0, 0)).getTextureNode();
}
