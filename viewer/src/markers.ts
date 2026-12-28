/** Things of known size beside the flight, to judge size and distance by. */
import {
  ConeGeometry,
  CylinderGeometry,
  Group,
  Mesh,
  MeshStandardNodeMaterial,
} from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';

import { toRenderPosition } from './frames.ts';
import { APRON_M } from './ground/marks.ts';

/** A traffic cone, in meters. */
const CONE = { height: 0.45, radius: 0.13 } as const;
/** A post as tall as a person, in bands. */
const POST = { height: 1.8, radius: 0.05, bands: 6, north: 13, east: -4 } as const;
const SEGMENTS = 24;

function standing(
  geometry: BufferGeometry,
  color: Color,
  place: readonly [north: number, east: number],
  middleM: number,
): Mesh {
  const mesh = new Mesh(geometry, new MeshStandardNodeMaterial({ color, roughness: 0.7 }));
  mesh.position.set(...toRenderPosition([place[0], place[1], -middleM]));
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

/** Cones at the apron's corners and halfway along its sides, and the post on the apron. */
export function buildMarkers(marker: Color, paint: Color): Group {
  const group = new Group();
  const places = [-APRON_M, 0, APRON_M];
  for (const north of places) {
    for (const east of places.filter((place) => place !== 0 || north !== 0)) {
      const cone = new ConeGeometry(CONE.radius, CONE.height, SEGMENTS);
      group.add(standing(cone, marker, [north, east], CONE.height / 2));
    }
  }
  const bandM = POST.height / POST.bands;
  for (let index = 0; index < POST.bands; index += 1) {
    const band = new CylinderGeometry(POST.radius, POST.radius, bandM, SEGMENTS);
    const color = index % 2 === 0 ? marker : paint;
    group.add(standing(band, color, [POST.north, POST.east], (index + 0.5) * bandM));
  }
  return group;
}
