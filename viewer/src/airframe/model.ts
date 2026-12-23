/** Fetches a glTF model to draw instead of an airframe's generated shape (#36). */
import { Camera, Group, Light, LoadingManager } from 'three/webgpu';
import type { Object3D } from 'three/webgpu';
import type { GLTF } from 'three/addons/loaders/GLTFLoader.js';

import { MODEL_ATTITUDE } from '../frames.ts';

/** The addresses of the models there are, by file name. */
export type ModelFiles = Readonly<Record<string, string>>;

/** What a model's own pictures and numbers have for an address. */
const INSIDE = /^(?:blob|data):/;

/** The address of the model called `name`. */
export function modelUrl(files: ModelFiles, name: string): string {
  const url = Object.hasOwn(files, name) ? files[name] : undefined;
  if (url === undefined) {
    const names = Object.keys(files).sort().join(', ');
    throw new Error(
      `There is no model called "${name}" in airframes/models. There: ${names || 'none'}.`,
    );
  }
  return url;
}

async function download(url: string): Promise<ArrayBuffer> {
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`the server answered ${String(response.status)}`);
  }
  return response.arrayBuffer();
}

/** Reads a model whose every part is in `file`. */
async function parse(file: ArrayBuffer): Promise<GLTF> {
  // Fetched only now: most airframes have no model.
  const { GLTFLoader } = await import('three/addons/loaders/GLTFLoader.js');
  const manager = new LoadingManager();
  const missing: string[] = [];
  manager.setURLModifier((url) => {
    if (INSIDE.test(url)) {
      return url;
    }
    missing.push(`it needs ${url}, which is not inside it`);
    return 'data:,';
  });
  manager.onError = (): void => {
    missing.push('a picture or buffer in it could not be read');
  };
  const [result] = await Promise.allSettled([new GLTFLoader(manager).parseAsync(file, '')]);
  // The loader leaves out a picture it cannot read, so what is missing counts first.
  const [reason] = missing;
  if (reason !== undefined) {
    throw new Error(reason);
  }
  if (result.status === 'rejected') {
    throw result.reason;
  }
  return result.value;
}

/** The parts of `model` that would light or film the scene. */
function intruders(model: Object3D): readonly Object3D[] {
  const found: Object3D[] = [];
  model.traverse((part) => {
    if (part instanceof Light || part instanceof Camera) {
      found.push(part);
    }
  });
  return found;
}

/** The model called `name`, on the screen's axes around its own origin. */
export async function loadModel(name: string, files: ModelFiles): Promise<Group> {
  const url = modelUrl(files, name);
  try {
    const { scene } = await parse(await download(url));
    for (const part of intruders(scene)) {
      part.removeFromParent();
    }
    const model = new Group();
    model.name = 'model';
    model.quaternion.set(...MODEL_ATTITUDE);
    return model.add(scene);
  } catch (error: unknown) {
    const reason = error instanceof Error ? error.message : String(error);
    throw new Error(`The model ${name} could not be read: ${reason}.`, { cause: error });
  }
}
