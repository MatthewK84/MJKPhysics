/** Builds an airframe to draw, and fetches its model first if it names one (#36). */
import { buildAirframe } from './build.ts';
import type { Vehicle } from './build.ts';
import type { AirframeColors } from './materials.ts';
import { modelFiles } from './model-files.ts';
import { loadModel } from './model.ts';
import type { ModelFiles } from './model.ts';
import type { AirframeShape } from './shape.ts';

/** The vehicle around its center of mass. Fails if its model is missing, broken or too costly. */
export async function loadAirframe(
  shape: AirframeShape,
  colors: AirframeColors,
  models: ModelFiles = modelFiles(),
): Promise<Vehicle> {
  const model = shape.model === undefined ? undefined : await loadModel(shape.model, models);
  return buildAirframe(shape, colors, model);
}
