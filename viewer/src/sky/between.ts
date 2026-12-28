/**
 * What the air does to the picture between the camera and what it sees (#64).
 *
 * Air takes light away and puts its own in its place. Over a long way through even air only its own is left,
 * which is the horizon's. So after a way that leaves the share T of the light, 1 - T of the horizon's is added:
 * Eq. (SKY-4). `viewer/tests/unit/haze.test.ts` compares this with the sum along the way.
 */
import { cameraPosition, exp, length, max, output, positionWorld, vec3, vec4 } from 'three/tsl';
import type { Node } from 'three/webgpu';

import { LOST_AT_GROUND } from './air.ts';
import type { SkyDome } from './dome.ts';
import type { FogLight } from './fog-light.ts';

/** Keeps a way through no air from dividing 0 by 0. */
const LEAST = 1e-9;

/** The power of e by which air and haze dim each color between the camera and what is drawn. */
function airBetween(distance: Node<'float'>): Node<'vec3'> {
  const { air, airHeightKm, haze, hazeHeightKm } = LOST_AT_GROUND;
  const km = distance.div(1000);
  const heightKm = cameraPosition.y.add(positionWorld.y).div(2 * 1000);
  const byAir = vec3(...air).mul(exp(heightKm.div(-airHeightKm)));
  const byHaze = vec3(...haze).mul(exp(heightKm.div(-hazeHeightKm)));
  return byAir.add(byHaze).mul(km);
}

/** The color of what is drawn, seen through the air, the haze and the `fog` in front of it. */
export function throughTheAir(dome: SkyDome, fog: FogLight): Node<'vec4'> {
  const away = positionWorld.sub(cameraPosition);
  const distance = max(length(away), LEAST);
  const byAir = airBetween(distance);
  const byFog = fog.between(cameraPosition.y, positionWorld.y, distance);
  const both = byAir.add(byFog);
  const left = exp(both.negate());
  const light = dome.haze
    .mul(byAir)
    .add(fog.toward(away.div(distance)).mul(byFog))
    .div(max(both, LEAST));
  return vec4(output.rgb.mul(left).add(light.mul(vec3(1).sub(left))), output.a);
}
