/**
 * The shapes of a pine and a shrub that are 1 high (#63): a trunk, and cards with a picture of leaves
 * (`sprays.ts`) for the branches. The axes are the screen's: up is y.
 */
import { BufferGeometry, Float32BufferAttribute, Vector3 } from 'three/webgpu';

import { mulberry32 } from '../ground/random.ts';
import type { PlantKind } from './woods.ts';

/** One point of a plant. */
interface Corner {
  readonly place: Vector3;
  readonly facing: Vector3;
  readonly uv: readonly [number, number];
  /** How much of its branch's flutter it has, 0 to 1, and when in the flutter the branch is, 0 to 1. */
  readonly loose: number;
  readonly phase: number;
  /** How much of the sky's light reaches it, 0 to 1: less near the trunk. */
  readonly open: number;
}

type Triangle = readonly [Corner, Corner, Corner];

const UP = new Vector3(0, 1, 0);
const TRUNK = { sides: 6, rings: 4, radius: 0.017 } as const;
/** The rows of a pine's branches, from the lowest to the top, and the branches in each. */
const PINE = { rows: 17, branches: 6, lowest: 0.14, reach: 0.21 } as const;
const SHRUB_CARDS = 34;
/** The golden angle, by which each branch is turned from the one before. */
const GOLDEN = Math.PI * (3 - Math.sqrt(5));

function around(angle: number): Vector3 {
  return new Vector3(Math.cos(angle), 0, Math.sin(angle));
}

/** Two triangles from four corners in order. */
function square([a, b, c, d]: readonly [Corner, Corner, Corner, Corner]): readonly Triangle[] {
  return [
    [a, b, c],
    [a, c, d],
  ];
}

function trunk(): readonly Triangle[] {
  const corner = (ring: number, side: number): Corner => {
    const height = ring / TRUNK.rings;
    const facing = around((side * 2 * Math.PI) / TRUNK.sides);
    const radius = TRUNK.radius * (1.05 - height);
    // It goes on below the ground, which may be lower than where it stands.
    const up = ring === 0 ? -0.08 : height;
    return {
      place: facing.clone().multiplyScalar(radius).setY(up),
      facing,
      // The middle of the twig in the picture, which is wood.
      uv: [0.05, 0.5],
      loose: 0,
      phase: 0,
      open: 0.7,
    };
  };
  const rings = Array.from({ length: TRUNK.rings }, (_, ring) => ring);
  const sides = Array.from({ length: TRUNK.sides }, (_, side) => side);
  return rings.flatMap((ring) =>
    sides.flatMap((side) =>
      square([
        corner(ring, side),
        corner(ring + 1, side),
        corner(ring + 1, side + 1),
        corner(ring, side + 1),
      ]),
    ),
  );
}

/** A card of leaves from `foot` along `along`, `across` to each side. */
interface Card {
  readonly foot: Vector3;
  readonly along: Vector3;
  readonly across: Vector3;
  readonly facing: Vector3;
  readonly phase: number;
  /** The part of the picture: 0 the pine's twig, 1 the shrub's leaves. */
  readonly half: 0 | 1;
  /** How much light its foot has. */
  readonly open: number;
}

function card({ foot, along, across, facing, phase, half, open }: Card): readonly Triangle[] {
  const corner = (far: number, side: number): Corner => {
    const place = foot.clone().addScaledVector(along, far).addScaledVector(across, side);
    return {
      place,
      facing: facing
        .clone()
        .addScaledVector(across, (side * 0.5) / across.length())
        .normalize(),
      uv: [(half + far) / 2, (side + 1) / 2],
      loose: far,
      phase,
      open: open + (1 - open) * far,
    };
  };
  return square([corner(0, -1), corner(1, -1), corner(1, 1), corner(0, 1)]);
}

/** A pine's branches: longer and hanging lower toward the ground. */
function pineBranches(): readonly Triangle[] {
  const random = mulberry32(7);
  const { rows, branches, lowest, reach } = PINE;
  return Array.from({ length: rows * branches }, (_, index) => {
    const share = (index + random() * 0.8) / (rows * branches);
    const height = lowest + (0.97 - lowest) * share;
    const outward = around(index * GOLDEN + 0.5 * random());
    const long = (reach * (1 - share) ** 0.75 + 0.035) * (0.8 + 0.4 * random());
    const rise = -0.25 + 0.95 * share;
    const along = outward.clone().addScaledVector(UP, rise).normalize().multiplyScalar(long);
    const flat = new Vector3().crossVectors(UP, outward);
    const over = new Vector3().crossVectors(along, flat).normalize();
    const facing = outward.clone().multiplyScalar(0.7).addScaledVector(UP, 0.7).normalize();
    const phase = random();
    const own = {
      foot: new Vector3(0, height, 0),
      along,
      facing,
      phase,
      half: 0,
      open: 0.35,
    } as const;
    // Two cards, across each other like a roof, so that it is seen from every side.
    return [1, -1].flatMap((side) => {
      const across = flat
        .clone()
        .multiplyScalar(0.8)
        .addScaledVector(over, 0.6 * side)
        .multiplyScalar(long * 0.5);
      return card({ ...own, across });
    });
  }).flat();
}

/** A shrub's leaves: tufts all over a dome. */
function shrubLeaves(): readonly Triangle[] {
  const random = mulberry32(11);
  return Array.from({ length: SHRUB_CARDS }, (_, index) => {
    const share = (index + 0.5) / SHRUB_CARDS;
    const outward = around(index * GOLDEN)
      .multiplyScalar(Math.sqrt(1 - share ** 2))
      .setY(share);
    const middle = outward.clone().multiply(new Vector3(0.42, 0.62, 0.42));
    middle.multiplyScalar(0.75 + 0.35 * random()).setY(middle.y + 0.16);
    const turn = around(2 * Math.PI * random()).addScaledVector(UP, random() - 0.5);
    const across = new Vector3().crossVectors(turn, outward).normalize().multiplyScalar(0.25);
    const along = new Vector3().crossVectors(outward, across).normalize().multiplyScalar(0.5);
    const foot = middle.clone().addScaledVector(along, -0.5);
    const open = 0.4 + 0.5 * share;
    return card({ foot, along, across, facing: outward, phase: random(), half: 1, open });
  }).flat();
}

/** A plant of a `kind`, 1 high, with its foot at the origin. */
export function plantShape(kind: PlantKind): BufferGeometry {
  const triangles = kind === 'pine' ? [...trunk(), ...pineBranches()] : shrubLeaves();
  const corners = triangles.flat();
  const geometry = new BufferGeometry();
  const set = (name: string, size: number, of: (corner: Corner) => readonly number[]): void => {
    geometry.setAttribute(name, new Float32BufferAttribute(corners.flatMap(of), size));
  };
  set('position', 3, ({ place }) => place.toArray());
  set('normal', 3, ({ facing }) => facing.toArray());
  set('uv', 2, ({ uv }) => uv);
  set('leaf', 3, ({ loose, phase, open }) => [loose, phase, open]);
  return geometry;
}
