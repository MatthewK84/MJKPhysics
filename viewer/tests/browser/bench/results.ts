/** What the bench answers. */
import type { PropellerShape } from '../../../src/airframe/shape.ts';

/** The light on a level matte card, in kilolux. */
export interface CardLight {
  readonly skyKlx: number;
  readonly sunKlx: number;
}

/** The light of black cards at some distances, in kcd/m²: all of it is the air's. */
export interface AirLight {
  readonly red: readonly number[];
  readonly green: readonly number[];
  readonly blue: readonly number[];
}

/** The draw calls an airframe adds to a picture. */
export interface AirframeCalls {
  readonly scenario: string;
  /** Without shadows. */
  readonly calls: number;
  /** With them: each shadow map in use draws the vehicle again. */
  readonly withShadows: number;
}

/** What the viewer says to a model it does not draw; empty if it draws it. */
export interface Refusal {
  readonly refused: string;
}

/** A propeller's opacity at a point of a picture taken along its axis. */
export interface BlurPoint {
  readonly atM: number;
  /** From the picture's right, in the direction the rotor turns. */
  readonly angleRad: number;
  /** The point's row, from 0 at the top of the picture to 1 at the bottom. */
  readonly row: number;
  readonly opacity: number;
}

/** A propeller in one picture. */
export interface BlurView {
  readonly spin: 'cw' | 'ccw';
  readonly turnedRad: number;
  readonly sweepRad: number;
  /** How far the rotor turns while the picture is read. */
  readonly readoutRad: number;
  readonly points: readonly BlurPoint[];
}

export interface BlurViews {
  readonly propeller: PropellerShape;
  readonly views: readonly BlurView[];
}

/** How the picture of a propeller changes as its speed rises a little at a time. */
export interface BlurSteps {
  readonly propeller: PropellerShape;
  readonly steps: readonly {
    readonly sweepRad: number;
    /** The most that the opacity of a point changed since the step before. */
    readonly most: number;
    /** The mean opacity of the picture. */
    readonly mean: number;
  }[];
}

/** A small ball as a lens shows it. */
export interface LensPoint {
  /** Its angle from the middle of the picture, and the way it is there: from the right, upward. */
  readonly angleRad: number;
  readonly directionRad: number;
  /** Where it is in the picture, in points from the middle. */
  readonly right: number;
  readonly up: number;
}

export interface LensView {
  readonly bend: number;
  readonly fovDeg: number;
  readonly points: readonly LensPoint[];
  /** An even sky's brightness over that in the middle, at points of the picture. */
  readonly sky: readonly { readonly right: number; readonly up: number; readonly light: number }[];
}

export interface LensViews {
  readonly widthPoints: number;
  readonly heightPoints: number;
  readonly views: readonly LensView[];
  /** The share of color values more than 5 of 255 apart when drawn straight and with the least bend. */
  readonly leastBent: number;
}

/** The vehicle's shadow in one picture. */
export interface ShadowView {
  /** The points of the picture inside it. */
  readonly points: number;
  /** The brightness of its darkest point, as a share of the brightness without it. */
  readonly darkest: number;
  /** Its middle, in meters from the start. */
  readonly north: number;
  readonly east: number;
  /** Its width along east, in meters. */
  readonly widthM: number;
}

/** The shadow in every picture taken of it. */
export interface ShadowViews {
  /** While the camera drifts. */
  readonly drifting: readonly ShadowView[];
  /** While the vehicle slides: the shadow's place is that relative to the vehicle's. */
  readonly slid: readonly ShadowView[];
}

/** What the instruments and plots take of a picture, in milliseconds. */
export interface InstrumentCost extends PictureCost {
  readonly plots: number;
}

/** What a part of the page takes of a picture, in milliseconds. */
export interface PictureCost {
  readonly pictures: number;
  readonly meanMs: number;
  /** 99 of 100 pictures take less. */
  readonly nearlyAllMs: number;
  readonly worstMs: number;
}

/** What all the overlays take. */
export interface OverlayCost {
  /** Finding out where everything goes, and writing the list. */
  readonly update: PictureCost;
  /** Handing a picture of them and nothing else to the graphics interface. */
  readonly drawn: PictureCost;
  /** The same for a picture of nothing. */
  readonly empty: PictureCost;
}

/** The size of the pictures of a made-up moment. */
export const ARROWS_PICTURE = { width: 1440, height: 960 };

/** From the camera to the vehicle of that moment, in meters. */
export const AWAY_M = 3;

/** A moment that no flight has: the forces are not each other's sum. Everything else is 0. */
export const MADE_UP: Readonly<Record<string, number>> = {
  drag_x: -0.6,
  aero_force_north: 6,
  aero_force_east: 9,
  aero_force_down: -14,
  aero_moment_x: 0.3,
  aero_moment_z: 0.2,
  velocity_east: -3,
  velocity_down: 1,
  rotor_force_x_0: 4,
  rotor_force_z_0: -10,
};

/** Where one arrow was painted in a picture. */
export interface ArrowView {
  /** The engine's name of its vector, without the axes. */
  readonly name: string;
  readonly bend: number;
  readonly fovDeg: number;
  /** Every point of its color, in points right of and above the middle. */
  readonly points: readonly (readonly [right: number, up: number])[];
}

/** A picture as one graphics interface draws it. */
export interface GraphicsPicture {
  readonly graphics: 'WebGPU' | 'WebGL2';
  /** The mean luminance of each square of the picture, in kcd/m². */
  readonly light: readonly number[];
}

/** What the effects make of simple things in even light (#66). */
export interface EffectsSeen {
  /** For ground beside a ball that lies on it. */
  readonly shade: readonly {
    /** The distance from where the ball touches, in radii. */
    readonly radii: number;
    /** The light there over the light on open ground. */
    readonly light: number;
  }[];
  /** For a still striped wall, how far points are from drawing each from many samples, from 0 to 1. */
  readonly edges: { readonly rough: number; readonly history: number };
  /** For a dark, transparent bar that turns quickly, then slowly. */
  readonly trails: readonly {
    /** The share of the light that is still missing where the bar was one picture ago. */
    readonly left: number;
    /** How dark the bar is where it is, over how dark it should be. */
    readonly shown: number;
  }[];
  /** For a bright spot in the dark. */
  readonly glare: {
    /** The light of the whole picture over that without glare. */
    readonly total: number;
    /** The light of the spot over that without glare. */
    readonly kept: number;
  };
}

/** The ground from one place, next to the heights that the engine has. */
export interface GroundView {
  /** Above the ground, in meters. */
  readonly eyeM: number;
  /** Points of the picture with ground. */
  readonly points: number;
  /** Points without ground that have some above them. */
  readonly holes: number;
  /** The worst error where the finest level is drawn as it is, in meters. */
  readonly nearM: number;
  /** For each level: the worst error in meters, and in points of a picture 1080 high. */
  readonly levels: readonly { readonly errorM: number; readonly points: number }[];
}

/** What `bench/plants.ts` measured (#63). */
export interface PlantView {
  /** The most that the graphics card's air differs from `airAt`, in m/s, at each moment. */
  readonly airErrorsMS: readonly number[];
  /** The fastest air on those maps, in m/s. */
  readonly fastestMS: number;
  /** Blades at places along the wind while a gust passes. */
  readonly gust: readonly GustPassed[];
  /** Shrubs and trees beside the aircraft while the gust passes. */
  readonly leaning: readonly Leaning[];
  /** The most that painted woods differ from those with trees, and how much of the ground they cover. */
  readonly woods: readonly number[];
}

/** How a row of plants leans while a gust passes. */
export interface Leaning {
  readonly kind: string;
  /** The middle of the time in which they lean more, in seconds. */
  readonly middleS: number;
  /** How far the tops are downwind in each picture, in plant heights: drawn whole, and as flat pictures. */
  readonly whole: readonly number[];
  readonly flat: readonly number[];
}

/** What the grass does at one place while a gust passes. */
export interface GustPassed {
  /** Downwind of the aircraft, in meters. */
  readonly beyondM: number;
  /** The middle of the time in which the blades are lower, in seconds. */
  readonly middleS: number;
  /** The height of the blades' tips before the gust and at its peak, in meters. */
  readonly beforeM: number;
  readonly lowestM: number;
}

/** How far a level's picture of clouds is from one with very many steps, on average. */
export interface QuickPicture {
  readonly tier: string;
  /** In the share of what is behind that shows through. */
  readonly left: number;
  /** In light, against the mean of the picture. */
  readonly light: number;
}

/** What `bench/clouds.ts` measured (#65). */
export interface CloudView {
  /** For each cover: the share of the sky that it hides, and the mean share of sunlight on the ground. */
  readonly covers: readonly {
    readonly name: string;
    readonly covered: number;
    readonly sunlight: number;
  }[];
  /** The share of places in shadow, or not, as the clouds toward the sun say. */
  readonly shadowsAgree: number;
  /** Dark, middling and bright parts of thick clouds, against a white sheet in the sun. */
  readonly brightness: readonly number[];
  /** The most that clouds change when they and the eye move together. */
  readonly carried: number;
  readonly quick: readonly QuickPicture[];
  /** The least of the sky that shows through after the clouds are taken away again. */
  readonly cleared: number;
}

/** How light lands beside its place, for spread.spec.ts (#66). All in points of the picture. */
export interface SpreadSeen {
  /** For a bright bar that moves in front of a dark wall. */
  readonly motion: {
    /** The mean difference from a bar smeared by as far as it goes, over the bar's light. */
    readonly off: number;
    /** The light of the whole picture over that without motion blur. */
    readonly total: number;
  };
  /** How much light a dark, still bar has where something bright moves behind it, over that thing's light. */
  readonly leaked: number;
  /** For a bright line, how wide its disk is and should be, nearer and farther than what is sharp. */
  readonly focus: readonly {
    readonly awayM: number;
    readonly radius: number;
    readonly expected: number;
    readonly total: number;
  }[];
  /** What a line that is in focus loses to its neighbors. */
  readonly sharp: number;
}

/** What rotors raise, for raised.spec.ts (#67). */
export interface RaisedView {
  /** The most that each formula on the graphics card is off, over its largest value. */
  readonly formulas: readonly {
    readonly name: string;
    readonly off: number;
  }[];
  /** The light that the spray over the pond stops, in square meters, over what its mass should stop. */
  readonly spray: number;
  /** The mean share of light that dust stops, seen from above, as far as 8 rotor radii out. */
  readonly dust: {
    readonly x500: number;
    readonly crazyflie: number;
    /** The X500 over concrete. */
    readonly paved: number;
  };
}

/** What sound.ts measures: the strongest tone of a rotor, where it should be, and its peak. */
export interface SoundHeard {
  readonly expectedHz: number;
  readonly hz: number;
  readonly peak: number;
}
