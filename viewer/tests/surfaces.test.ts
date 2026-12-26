/**
 * The check of issue #52: a control surface drawn in flight stands at the angle that the engine has its
 * actuator at. The angle is measured from the corners of what is drawn, for every example route.
 */
import assert from 'node:assert/strict';
import { readFileSync, readdirSync } from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { Vector3 } from 'three/webgpu';

import { buildAirframe } from '../src/airframe/build.ts';
import type { Vehicle } from '../src/airframe/build.ts';
import type { AirframeShape, SurfaceShape } from '../src/airframe/shape.ts';
import { loadEngine } from '../src/engine.ts';
import type { Flight } from '../src/engine.ts';
import { toRenderPosition } from '../src/frames.ts';
import { poseAt, poseLayout, readPose } from '../src/interpolate.ts';
import { surfaceLine } from '../src/overlays/surface-line.ts';
import { GRAY, cornersOf } from './drawn.ts';

const ROUTES = fileURLToPath(new URL('../../scenarios/fixed-wing/', import.meta.url));
const WASM = new URL('../src/wasm/mjk_wasm_bg.wasm', import.meta.url);
/** Far less than one can see, and what 32-bit places are good for. */
const WITHIN_RAD = 1e-5;
const FLOWN_S = 60;

const engine = await loadEngine(readFileSync(WASM));
const layout = poseLayout([...engine.fields, ...engine.telemetryFields]);

/** The state and the telemetry of `flight` now, as the worker sends them. */
function rowOf(flight: Flight): Float64Array {
  return Float64Array.of(...flight.state(), ...flight.telemetry());
}

/** The angle by which the drawn `surface` has turned, measured at its rearmost corner. */
function drawnAngle(vehicle: Vehicle, { name, hinge, axis }: SurfaceShape): number {
  const about = new Vector3(...toRenderPosition(axis));
  const middle = new Vector3(...toRenderPosition(hinge));
  const fromAxis = (place: Vector3): number => place.clone().cross(about).length();
  const [rearmost] = cornersOf(vehicle.group, name).toSorted(
    (one, other) => fromAxis(other.own) - fromAxis(one.own),
  );
  assert.ok(rearmost !== undefined);
  const now = rearmost.drawn.clone().sub(middle);
  const [from, to] = [rearmost.own, now].map((place) => place.clone().projectOnPlane(about));
  assert.ok(from !== undefined && to !== undefined);
  return Math.atan2(from.clone().cross(to).dot(about), from.dot(to));
}

/** The angle at which the overlay's line stands from where it is at 0. */
function overlayAngle(shape: AirframeShape, surface: SurfaceShape, angleRad: number): number {
  const line = surfaceLine(shape, surface);
  assert.ok(line !== undefined);
  const [from, to] = [0, angleRad].map((at) => new Vector3(...line.toward(at)));
  assert.ok(from !== undefined && to !== undefined);
  const about = new Vector3(...surface.axis);
  return Math.atan2(from.clone().cross(to).dot(about), from.dot(to));
}

for (const file of readdirSync(ROUTES)) {
  void test(`${file}: every surface is drawn at its actuator's angle`, () => {
    const route = readFileSync(path.join(ROUTES, file), 'utf8');
    const airframe = readFileSync(path.join(ROUTES, engine.airframeFile(route)), 'utf8');
    const shape = engine.airframeShape(route, airframe);
    const vehicle = buildAirframe(shape, GRAY);
    const flight = engine.start(route, airframe);
    const largest = shape.surfaces.map(() => 0);
    let before = readPose(rowOf(flight), layout);
    for (let second = 0; second < FLOWN_S; second += 1) {
      flight.step(1000);
      const state = rowOf(flight);
      const pose = readPose(state, layout);
      vehicle.deflect(poseAt(before, pose, pose.timeS).surfaces);
      before = pose;
      for (const [place, surface] of shape.surfaces.entries()) {
        const name = `surface_angle_${String(surface.index)}`;
        const simulated = state[engine.fieldIndex(name)] ?? Number.NaN;
        const drawn = drawnAngle(vehicle, surface);
        assert.ok(Math.abs(drawn - simulated) < WITHIN_RAD, `${name}: ${String(drawn)}`);
        const overlay = overlayAngle(shape, surface, simulated);
        assert.ok(Math.abs(overlay - simulated) < 1e-12, `${name}: ${String(overlay)}`);
        largest[place] = Math.max(largest[place] ?? 0, Math.abs(simulated));
      }
    }
    flight.dispose();
    // They did move, or there would be nothing to see.
    assert.ok(Math.max(...largest) > 0.01, largest.join(', '));
  });
}
