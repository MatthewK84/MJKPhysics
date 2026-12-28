/** Cameras: how each looks at a vehicle, and that no switch jumps (#38). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Euler, PerspectiveCamera, Quaternion, Vector3 } from 'three/webgpu';

import { offsetBetween, shifted } from '../../src/cameras/blend.ts';
import { chase, headingOf } from '../../src/cameras/chase.ts';
import { fpv, mountOf } from '../../src/cameras/fpv.ts';
import { free } from '../../src/cameras/free.ts';
import { wayOf } from '../../src/cameras/input.ts';
import {
  fovFor,
  frameOf,
  lensAngle,
  lensLight,
  lensRadius,
  straightness,
} from '../../src/cameras/lens.ts';
import { CAMERA_NAMES, cameraCalled, cameraOfKey } from '../../src/cameras/names.ts';
import type { CameraName } from '../../src/cameras/names.ts';
import { observer } from '../../src/cameras/observer.ts';
import { orbit } from '../../src/cameras/orbit.ts';
import { CameraRig } from '../../src/cameras/rig.ts';
import { atRest, pointSpringStep, springStep } from '../../src/cameras/spring.ts';
import type { Spring } from '../../src/cameras/spring.ts';
import { NO_STEERING } from '../../src/cameras/view.ts';
import type { Moment, Subject, View } from '../../src/cameras/view.ts';

const ASPECT = 16 / 9;
const DEG = Math.PI / 180;
const MOUNTED = { tiltDeg: 10, lens: 'fisheye' } as const;

function near(actual: number, expected: number, within: number, what = ''): void {
  const difference = Math.abs(actual - expected);
  assert.ok(difference <= within, `${what} ${String(actual)} is not ${String(expected)}`);
}

function nearPoint(actual: Vector3, expected: Vector3, within = 1e-9): void {
  assert.ok(actual.distanceTo(expected) <= within, `${actual.toArray().join()} is elsewhere`);
}

/** A vehicle 0.8 m across, in place and attitude at will. */
function subjectAt(place: Vector3, attitude = new Quaternion(), timeS = 0): Subject {
  const mount = new Vector3(0, 0.05, -0.1);
  return { place, timeS, attitude, spanM: 0.8, mount, groundM: () => 0 };
}

/** A vehicle that circles, climbs and sinks, and turns and leans as it goes. */
function flying(timeS: number): Subject {
  const place = new Vector3(3 * Math.cos(timeS), 5 + Math.sin(2 * timeS), 3 * Math.sin(timeS));
  const attitude = new Euler(0.3 * Math.sin(3 * timeS), -timeS, 0.2 * Math.cos(timeS), 'YXZ');
  return subjectAt(place, new Quaternion().setFromEuler(attitude), timeS);
}

function momentAt(subject: Subject, dtS: number): Moment {
  return { subject, steering: NO_STEERING, dtS, aspect: ASPECT };
}

/** Where `point` is in the picture: 0, 0 is the middle, and 1 the upper or right edge. */
function inPicture({ position, attitude, fovDeg }: View, point: Vector3): Vector3 {
  const camera = new PerspectiveCamera(fovDeg, ASPECT, 0.05, 6000);
  camera.position.copy(position);
  camera.quaternion.copy(attitude);
  camera.updateMatrixWorld();
  return point.clone().project(camera);
}

void test('a spring step is the solution of its equation', () => {
  const [rate, pace] = [7, 3];
  const start: Spring = { value: 2, speed: -5 };
  // The equation in tiny steps: x'' = rate^2 (goal - x) - 2 rate x'.
  const steps = 200_000;
  const dtS = 0.5 / steps;
  let { value, speed } = start;
  for (let step = 0; step < steps; step += 1) {
    const goal = 1 + pace * dtS * (step + 0.5);
    const middle = value + (speed * dtS) / 2;
    speed += (rate ** 2 * (goal - middle) - 2 * rate * speed) * dtS;
    value = middle + (speed * dtS) / 2;
  }
  const solved = springStep(start, 1, 1 + pace * 0.5, rate, 0.5);
  near(solved.value, value, 1e-4);
  near(solved.speed, speed, 1e-3);
});

void test('a spring does not depend on how a time is divided into steps', () => {
  const [from, to, start] = [1, 4, { value: 0, speed: 2 }];
  const whole = springStep(start, from, to, 10, 0.4);
  for (const steps of [2, 13, 58]) {
    let spring: Spring = start;
    for (let step = 0; step < steps; step += 1) {
      const goal = (share: number): number => from + ((to - from) * share) / steps;
      spring = springStep(spring, goal(step), goal(step + 1), 10, 0.4 / steps);
    }
    near(spring.value, whole.value, 1e-12);
    near(spring.speed, whole.speed, 1e-11);
  }
});

void test('a spring comes to rest without passing its goal, and trails something steady', () => {
  let spring: Spring = { value: 1, speed: 0 };
  for (let step = 0; step < 100; step += 1) {
    const next = springStep(spring, 0, 0, 8, 0.02);
    assert.ok(next.value >= 0 && next.value < spring.value);
    spring = next;
  }
  // 5 m/s at a rate of 10/s is 1 m behind.
  const follower = pointSpringStep(
    atRest(new Vector3()),
    new Vector3(),
    new Vector3(50, 0, 0),
    10,
    10,
  );
  nearPoint(follower.value, new Vector3(49, 0, 0));
  nearPoint(follower.speed, new Vector3(5, 0, 0));
  assert.deepEqual(springStep({ value: 3, speed: 4 }, 0, 9, 8, 0), { value: 3, speed: 4 });
});

void test('the chase camera is behind the vehicle whichever way it heads', () => {
  const place = new Vector3(4, 5, -6);
  for (const headingDeg of [0, 90, 200]) {
    const attitude = new Quaternion().setFromEuler(new Euler(0.2, headingDeg * DEG, 0.1, 'YXZ'));
    const subject = subjectAt(place, attitude);
    const view = chase.view(chase.start(subject), subject, ASPECT);
    const ahead = new Vector3(0, 0, -1).applyAxisAngle(new Vector3(0, 1, 0), headingDeg * DEG);
    near(view.position.clone().sub(place).dot(ahead), -2.5 * 0.8, 1e-9);
    near(view.position.y - place.y, 0.8 * 0.8, 1e-9);
    const middle = inPicture(view, place);
    near(middle.x, 0, 1e-9);
    near(middle.y, 0, 1e-9);
  }
});

void test('a vehicle whose nose points straight up keeps the heading it had', () => {
  const up = new Quaternion().setFromEuler(new Euler(90 * DEG, 1, 0, 'YXZ'));
  assert.equal(headingOf(up, 0.4), 0.4);
  near(headingOf(new Quaternion().setFromEuler(new Euler(0.5, 1, 0, 'YXZ')), 0.4), 1, 1e-12);
});

void test('the chase camera moves the same at 30 and at 144 frames a second', () => {
  const at = (rate: number): Vector3 => {
    const place = (frame: number): Vector3 => new Vector3((6 * frame) / rate, 5, 0);
    let state = chase.start(subjectAt(place(0)));
    for (let frame = 1; frame <= 2 * rate; frame += 1) {
      state = chase.step(state, momentAt(subjectAt(place(frame)), 1 / rate));
    }
    return chase.view(state, subjectAt(place(2 * rate)), ASPECT).position;
  };
  nearPoint(at(30), at(144));
});

void test('dragging and the wheel move the orbit, within limits and above the ground', () => {
  const subject = subjectAt(new Vector3(0, 1, 0));
  const steered = (drag: readonly [number, number], zoom: number): View => {
    const moment = { ...momentAt(subject, 0.01), steering: { ...NO_STEERING, drag, zoom } };
    return orbit.view(orbit.step(orbit.start(subject), moment), subject, ASPECT);
  };
  const distance = ({ position }: View): number => position.distanceTo(subject.place);
  near(distance(steered([0, 0], 0)), 3 * 0.8, 1e-9);
  near(distance(steered([1, 0], Math.log(2))), 6 * 0.8, 1e-9);
  near(distance(steered([0, 0], -9)), 0.8, 1e-9);
  // Dragging down looks from higher up, but never from straight above.
  assert.ok(steered([0, 0.5], 0).position.y > steered([0, 0], 0).position.y);
  near(steered([0, 9], 0).position.y - 1, 3 * 0.8 * Math.sin(85 * DEG), 1e-9);
  near(steered([0, -9], 0).position.y, 0.05, 1e-12);
});

void test('the mounted camera sits on the nose, turns with it and looks up by its tilt', () => {
  const attitude = new Quaternion().setFromEuler(new Euler(0, 90 * DEG, 0));
  const subject = subjectAt(new Vector3(1, 2, 3), attitude);
  const view = fpv({ tiltDeg: 20, lens: 'ordinary' }).view(null, subject, ASPECT);
  // Turned left by a right angle, the nose points west.
  nearPoint(view.position, new Vector3(0.9, 2.05, 3));
  const ahead = new Vector3(0, 0, -1).applyQuaternion(view.attitude);
  nearPoint(ahead, new Vector3(-Math.cos(20 * DEG), Math.sin(20 * DEG), 0));
  near(view.fovDeg, fovFor(90, ASPECT, 1), 1e-12);
  const body = { center: [0.01, 0.02, -0.03], size: [0.2, 0.1, 0.04] } as const;
  nearPoint(mountOf({ body, fuselages: [] }), new Vector3(0.02, 0.05, -0.11));
  // An aircraft with a fuselage has it on the nose.
  const nose = { center: [0.4, 0, -0.02], widthM: 0.03, heightM: 0.02 } as const;
  nearPoint(mountOf({ body, fuselages: [[nose]] }), new Vector3(0, 0.02, -0.4));
});

void test('the observer stays put and zooms so that the vehicle fills a fifth of the height', () => {
  const eyes = new Vector3(-5.66, 1.7, 5.66);
  for (const place of [new Vector3(0, 5, 0), new Vector3(10, 5, -10), new Vector3(0, 60, 0)]) {
    const subject = subjectAt(place);
    const view = observer.view(observer.start(subject), subject, ASPECT);
    nearPoint(view.position, eyes);
    const middle = inPicture(view, place);
    near(Math.hypot(middle.x, middle.y), 0, 1e-9);
    const top = place.clone().add(new Vector3(0, 0.4, 0).applyQuaternion(view.attitude));
    near(inPicture(view, top).y, 0.2, 1e-9);
  }
  const far = subjectAt(new Vector3(0, 5000, 0));
  assert.equal(observer.view(observer.start(far), far, ASPECT).fovDeg, 2);
  const close = subjectAt(new Vector3(-5, 1.7, 5));
  assert.equal(observer.view(observer.start(close), close, ASPECT).fovDeg, 45);
});

void test('keys fly the free camera where it looks', () => {
  assert.deepEqual(wayOf(new Set(['KeyW', 'KeyD', 'KeyA', 'KeyE', 'KeyX'])), [0, 1, 1]);
  assert.deepEqual(wayOf(new Set()), [0, 0, 0]);
  const attitude = new Quaternion().setFromEuler(new Euler(0, -90 * DEG, 0));
  const subject = subjectAt(new Vector3());
  let state = free.startFrom?.({ position: new Vector3(0, 2, 0), attitude, fovDeg: 20, bend: 0 });
  assert.ok(state !== undefined);
  const steering = { ...NO_STEERING, move: wayOf(new Set(['KeyW'])) };
  for (let step = 0; step < 100; step += 1) {
    state = free.step(state, { ...momentAt(subject, 0.02), steering });
  }
  // Two seconds eastward at 4 m/s, less what the spring trails by.
  nearPoint(free.view(state, subject, ASPECT).position, new Vector3(8 - (2 * 4) / 12, 2, 0), 1e-6);
  const down = free.step(state, {
    ...momentAt(subject, 0.02),
    steering: { ...NO_STEERING, drag: [0, -9] },
  });
  near(
    new Vector3(0, 0, -1).applyQuaternion(free.view(down, subject, ASPECT).attitude).y,
    -Math.sin(89 * DEG),
    1e-9,
  );
});

void test('names and keys choose cameras, and others are refused', () => {
  assert.equal(cameraCalled('fpv'), 'fpv');
  assert.throws(() => cameraCalled('drone'), /no camera called "drone".* chase, orbit, fpv/);
  assert.deepEqual(['1', '6', '7', '0', 'a'].map(cameraOfKey), [
    'chase',
    'path',
    undefined,
    undefined,
    undefined,
  ]);
});

void test('a lens is ordinary at one end, a fisheye at the other, and turns back', () => {
  for (const rad of [0, 0.1, 0.8, 1.2]) {
    near(lensRadius(rad, 1), Math.tan(rad), 1e-12);
    near(lensRadius(rad, straightness(1)), rad, 6e-5);
    // The light of an ordinary lens falls with the fourth power of the cosine.
    near(lensLight(rad, 1), Math.cos(rad) ** 4, 1e-12);
    for (const k of [straightness(1), 0.4, 1]) {
      near(lensAngle(lensRadius(rad, k), k), rad, 1e-12);
    }
  }
  near(lensLight(1, straightness(1)), Math.cos(1) * Math.sin(1), 1e-4);
  assert.deepEqual([-0.1, 0, 0.5, 1, 1.1].map(straightness), [1, 1, 0.5, 0.01, 0.01]);
});

void test('the light at the edge is what the solid angle and the lens opening leave', () => {
  // Light through an opening seen at an angle, spread over the ring of the picture it falls on.
  const step = 1e-5;
  for (const k of [straightness(1), 0.5, 1]) {
    for (const rad of [0.3, 0.9, 1.2]) {
      const ring = lensRadius(rad, k) * (lensRadius(rad + step, k) - lensRadius(rad - step, k));
      near(lensLight(rad, k), (Math.cos(rad) * Math.sin(rad) * 2 * step) / ring, 1e-6);
    }
  }
});

void test('the straight picture holds all of the bent one, up to its corners', () => {
  near(fovFor(90, 1, 1), 90, 1e-12);
  near(Math.tan((fovFor(90, 2, 1) / 2) * DEG), 0.5, 1e-12);
  // A fisheye's picture is as high as its angle, so half as high is half the angle.
  near(fovFor(120, 2, straightness(1)), 60, 0.01);
  near(frameOf(90, ASPECT, 1).shown, 1, 1e-12);
  near(frameOf(90, ASPECT, 1).drawn, 1, 1e-12);
  for (const k of [straightness(1), 0.5]) {
    const { shown, drawn } = frameOf(67.5, ASPECT, k);
    for (const [across, up] of [
      [1, 1],
      [1, 0],
      [0, 1],
      [0.5, 1],
    ] as const) {
      const radius = shown * Math.hypot(across * ASPECT, up);
      const stretch = Math.tan(lensAngle(radius, k)) / radius;
      assert.ok(up * shown * stretch <= drawn + 1e-12);
      assert.ok(across * ASPECT * shown * stretch <= ASPECT * drawn + 1e-12);
    }
  }
});

void test('a window higher than wide sees less instead of folding over', () => {
  const k = straightness(1);
  const { shown, drawn } = frameOf(fovFor(120, 0.5, k), 0.5, k);
  near(lensAngle(shown * Math.hypot(0.5, 1), k), 75 * DEG, 1e-9);
  near(drawn * Math.hypot(0.5, 1), Math.tan(75 * DEG), 1e-9);
});

/** A change of camera at a time. */
type Switch = readonly [timeS: number, name: CameraName];

/** Everything in a view that could jump: the place, two directions, the angle seen and the lens. */
function numbersOf({ position, attitude, fovDeg, bend }: View): readonly number[] {
  const ahead = new Vector3(0, 0, -1).applyQuaternion(attitude);
  const up = new Vector3(0, 1, 0).applyQuaternion(attitude);
  return [...position.toArray(), ...ahead.toArray(), ...up.toArray(), fovDeg * DEG, bend];
}

/** The greatest speed and acceleration of anything in the view, from 0.5 s to 2.5 s. */
function roughness(first: CameraName, switches: readonly Switch[], dtS: number): readonly number[] {
  const rig = new CameraRig(first, MOUNTED, momentAt(flying(0), dtS));
  const views: (readonly number[])[] = [];
  for (let step = 1; step * dtS < 2.5; step += 1) {
    rig.step(momentAt(flying(step * dtS), dtS));
    const due = switches.find(([timeS]) => Math.round(timeS / dtS) === step);
    if (due !== undefined) {
      rig.choose(due[1], false);
    }
    views.push(numbersOf(rig.view));
  }
  const rates = (rows: readonly (readonly number[])[]): readonly (readonly number[])[] =>
    rows
      .slice(1)
      .map((row, index) =>
        row.map((value, place) => (value - (rows[index]?.[place] ?? Number.NaN)) / dtS),
      );
  const speeds = rates(views.slice(Math.round(0.5 / dtS)));
  const most = (rows: readonly (readonly number[])[]): number =>
    rows.flat().reduce((greatest, value) => Math.max(greatest, Math.abs(value)), 0);
  return [most(speeds), most(rates(speeds))];
}

const PAIRS = CAMERA_NAMES.flatMap((from) =>
  CAMERA_NAMES.filter((to) => to !== from).map((to) => [from, to] as const),
);

void test('no switch jumps, in place, direction or zoom, nor in how fast they change', () => {
  assert.equal(PAIRS.length, 30);
  for (const [from, to] of PAIRS) {
    for (const switches of [
      [[1, to]],
      // Back again before the blend is over.
      [
        [1, to],
        [1.1, from],
      ],
    ] as const satisfies readonly (readonly Switch[])[]) {
      const [speed = 0, push = 0] = roughness(from, switches, 1 / 500);
      const [halfSpeed = 0, halfPush = 0] = roughness(from, switches, 1 / 1000);
      // A jump in half the time is twice the speed; a jump in speed is twice the acceleration.
      const what = `${from} to ${to}, ${String(switches.length)} switches`;
      assert.ok(halfSpeed < 1.05 * speed, `${what}: speed ${String([speed, halfSpeed])}`);
      assert.ok(halfPush < 1.1 * push, `${what}: acceleration ${String([push, halfPush])}`);
    }
  }
});

void test('views that turn past opposite directions are blended the short way on', () => {
  const turned = (yawDeg: number): View => ({
    position: new Vector3(),
    attitude: new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), yawDeg * DEG),
    fovDeg: 45,
    bend: 0,
  });
  const still = { before: turned(0), now: turned(0) };
  const offset = offsetBetween({ before: turned(179), now: turned(181) }, still, 0.1);
  // 2 degrees in 0.1 s, not 358 the other way.
  near(offset.turn.speed.length(), 20 * DEG, 1e-9);
  near(shifted(still.now, offset).attitude.angleTo(turned(181).attitude), 0, 1e-7);
});

void test('a switch is over after two seconds, and a cut at once', () => {
  for (const cut of [false, true]) {
    const rig = new CameraRig('chase', MOUNTED, momentAt(flying(0), 0.01));
    const only = new CameraRig('fpv', MOUNTED, momentAt(flying(0), 0.01));
    rig.step(momentAt(flying(0.01), 0.01));
    rig.choose('fpv', cut);
    assert.equal(rig.name, 'fpv');
    const steps = cut ? 1 : 200;
    for (let step = 1; step <= steps; step += 1) {
      rig.step(momentAt(flying(0.01 + step / 100), 0.01));
      only.step(momentAt(flying(0.01 + step / 100), 0.01));
    }
    nearPoint(rig.view.position, only.view.position, cut ? 0 : 1e-4);
  }
});

void test('only the camera on the screen is steered, and a restart puts all in place', () => {
  const still = momentAt(subjectAt(new Vector3(0, 5, 0)), 0.01);
  const rig = new CameraRig('chase', MOUNTED, still);
  const orbiting = new CameraRig('orbit', MOUNTED, still).view;
  rig.step({ ...still, steering: { ...NO_STEERING, drag: [1, 0] } });
  rig.choose('orbit', true);
  rig.step(still);
  nearPoint(rig.view.position, orbiting.position);
  const moved = momentAt(subjectAt(new Vector3(100, 5, 0)), 0.01);
  rig.choose('chase', false);
  rig.restart(moved);
  nearPoint(rig.view.position, new CameraRig('chase', MOUNTED, moved).view.position);
});
