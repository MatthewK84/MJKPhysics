/* tslint:disable */
/* eslint-disable */

/**
 * An airframe's shape.
 */
export class AirframeDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * Width of the arms.
     */
    readonly arm_width: number;
    /**
     * The battery, a box, if the file says where it is.
     */
    readonly battery: Float64Array | undefined;
    /**
     * The central body, a box.
     */
    readonly body: Float64Array;
    /**
     * Where the airframe's drag acts, if the file gives it any.
     */
    readonly center_of_pressure: Float64Array | undefined;
    /**
     * The body's color, `#rrggbb`, if the file gives one.
     */
    readonly color: string | undefined;
    /**
     * What the body and arms are made of, as `[visual]` names it.
     */
    readonly frame_material: string;
    /**
     * Fuselages, pods and booms.
     */
    readonly fuselages: FuselageDrawing[];
    /**
     * What the vehicle stands on, as `[visual]` names it, if the file says.
     */
    readonly landing_gear: string | undefined;
    /**
     * From the underside of the body to the ground, if the vehicle stands on anything.
     */
    readonly landing_gear_height: number | undefined;
    /**
     * The mass in kilograms, for the scale of the forces drawn on the airframe.
     */
    readonly mass: number;
    /**
     * The file name of a glTF model to draw instead of the body, arms, motors, battery and landing
     * gear, if the file gives one.
     */
    readonly model: string | undefined;
    /**
     * Diameter of each motor.
     */
    readonly motor_diameter: number;
    /**
     * Height of each motor.
     */
    readonly motor_height: number;
    /**
     * The propellers that rotors carry.
     */
    readonly propellers: PropellerDrawing[];
    /**
     * The airframe's reference point, where a model's origin goes.
     */
    readonly reference: Float64Array;
    /**
     * Every control surface, in the airframe file's order.
     */
    readonly surfaces: SurfaceDrawing[];
    /**
     * Wings, tails and fins.
     */
    readonly wings: WingDrawing[];
}

/**
 * A fuselage's cross-sections.
 */
export class FuselageDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The elliptical cross-sections, nose to tail. Five numbers each: the center, the width and
     * the height.
     */
    readonly sections: Float64Array;
}

/**
 * Uneven ground.
 */
export class Landscape {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The heights above the start, in rows from the south, each from west to east.
     */
    readonly heights: Float64Array;
    /**
     * How many heights there are to the north and to the east.
     */
    readonly points: Uint32Array;
    /**
     * The southwest corner, north and east of the start.
     */
    readonly southwest: Float64Array;
    /**
     * The distance between two heights.
     */
    readonly spacing: number;
}

/**
 * A propeller, and the rotors that carry one.
 */
export class PropellerDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * Number of blades.
     */
    readonly blades: number;
    /**
     * Tip radius.
     */
    readonly radius: number;
    /**
     * The rotors that carry it.
     */
    readonly rotors: RotorDrawing[];
    /**
     * The outline of the blade's section, in chords: two numbers a point, aft and up.
     */
    readonly section: Float64Array;
    /**
     * The blade's stations, root to tip. Three numbers each: radius and chord over the tip
     * radius, and twist.
     */
    readonly stations: Float64Array;
}

/**
 * A rotor's place and direction.
 */
export class RotorDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The direction of its thrust, of length 1.
     */
    readonly axis: Float64Array;
    /**
     * The hub, where its thrust acts.
     */
    readonly hub: Float64Array;
    /**
     * Its place in the airframe file, from 0, which is also its place in the state.
     */
    readonly index: number;
    /**
     * Which way it turns, seen from the side its thrust points to: `cw` or `ccw`.
     */
    readonly spin: string;
}

/**
 * What is around a flight.
 */
export class Scenery {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The ground, if it is uneven. The second call has none: its heights take 8 MB.
     */
    take_terrain(): Landscape | undefined;
    /**
     * The sides of the battery that can come off.
     */
    readonly battery: Float64Array | undefined;
    /**
     * Each gust's start, its velocity at its peak (north, east, down), the air until then, and 1 if it
     * falls again or 0 if it stays: six numbers.
     */
    readonly gusts: Float64Array;
    /**
     * What each solid is: `building`, `pole`, `trunk`, `crown` or `net`.
     */
    readonly kinds: string[];
    /**
     * The sides of the box on the rope; none for a point or without a load.
     */
    readonly load: Float64Array | undefined;
    /**
     * How much the ground rises for each meter north, and for each meter east.
     */
    readonly rise: Float64Array;
    /**
     * The rope's length, if there is one.
     */
    readonly rope: number | undefined;
    /**
     * Each solid's center (north, east, down), its size along its own axes, and its attitude, scalar
     * first: ten numbers.
     */
    readonly solids: Float64Array;
    /**
     * The steady wind 2 m above the ground, north, east and down; none without a wind.
     */
    readonly wind: Float64Array | undefined;
}

/**
 * A scenario or a route in flight, with a copy of its state for JavaScript to read in place.
 */
export class Sim {
    free(): void;
    [Symbol.dispose](): void;
    /**
     * Hands the vehicle to a pilot, whose sticks stand like this until the next call: each from −1
     * to 1, positive to the right, back for `pitch` and up for `throttle`. `mode` is `"angle"`,
     * `"altitude"` or `"position"`, or `"acro"`, in which `roll`, `pitch` and `yaw` are body rates
     * in rad/s instead. The engine reads them every 20 ticks and records what it reads.
     *
     * # Errors
     *
     * Throws a `ConfigError` for another mode or a value out of range, and a `SimulationError` if the airframe's
     * controller has no pilot's modes or a route is flown.
     */
    command(mode: string, roll: number, pitch: number, yaw: number, throttle: number): void;
    /**
     * Has the aircraft do what an autopilot outside the engine said, from now until the next call: `motors`
     * has the command to the ESC of each rotor, from 0 to 1, and `surfaces` where each control surface
     * goes, from −1 to 1; those left out are 0. A run log of such a flight has them.
     *
     * # Errors
     *
     * Throws a `ConfigError` for another number of motors, too many surfaces or a value out of range, and
     * a `SimulationError` once a pilot flies.
     */
    drive(motors: Float64Array | number[], surfaces: Float64Array | number[]): void;
    /**
     * True at the scenario's end, or where a piloted flight came down.
     */
    finished(): boolean;
    /**
     * The ticks from the scenario's start to its end.
     */
    length(): number;
    /**
     * Works out where the rotors and the main wing carry their thrust and lift now, and returns the
     * address of the numbers, as `snapshot_ptr`. `loading_shape` says how many there are of what. They
     * change only at the next call.
     */
    loading(): number;
    /**
     * Starts a scenario or a route from the text of its file and of the airframe file it names
     * (`airframe_file` says which), and from the contents of the `terrain` file, if it names one
     * (`terrain_file` says which). `seed` replaces the scenario's own, as `mjk run --seed` does. `design` is
     * the airframe file that the controllers were designed for, if they do not know what they fly: a run
     * log of a batch has one.
     *
     * # Errors
     *
     * Throws a `ConfigError` if either text is malformed or the airframe is not a quadrotor, or for a
     * route not a fixed-wing aircraft, and
     * a `SimulationError` if the vehicle cannot be built or trimmed in hover.
     */
    constructor(scenario_toml: string, airframe_toml: string, seed?: bigint | null, terrain?: Uint8Array | number[] | null, design?: string | null);
    /**
     * The flight so far as a run log, which `mjk replay` flies again and checks.
     *
     * # Errors
     *
     * Throws a `SimulationError` if the log cannot be written as JSON, which its types rule out.
     */
    run_log(): string;
    /**
     * The master seed it flies with.
     */
    seed(): bigint;
    /**
     * The address of the snapshot in WebAssembly memory: 64-bit floats, one for each of
     * `snapshot_fields`, in that order. It holds until `free`.
     */
    snapshot_ptr(): number;
    /**
     * The fingerprint of the state now, as `mjk run` prints it.
     */
    state_hash(): string;
    /**
     * Advances by `ticks` milliseconds of flight, or by as many as are left, updates the
     * snapshot and the telemetry, and returns how many were flown. Allocates nothing.
     *
     * # Errors
     *
     * Throws a `NumericalError` naming the quantity if the state stops being finite; the
     * snapshot then shows the state at that tick.
     */
    step(ticks: number): number;
    /**
     * The address of the telemetry, one 64-bit float for each of `telemetry_fields`, as
     * `snapshot_ptr`. A quantity the flight does not have is NaN.
     */
    telemetry_ptr(): number;
    /**
     * How fast a piloted flight was, in m/s, when it came down to height 0 and so ended.
     */
    touchdown_speed(): number | undefined;
}

/**
 * A piece of a wing, straight between two sections.
 */
export class StripDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The inner section, then the outer one. Nine numbers each: the leading edge, the vector from
     * there to the trailing edge, and one as long square to it, toward the upper surface.
     */
    readonly ends: Float64Array;
    /**
     * Where the hinge is, in chords from the leading edge, if there is one.
     */
    readonly hinge: number | undefined;
    /**
     * The control surface behind the hinge, by its place in the airframe file, if there is one.
     */
    readonly surface: number | undefined;
}

/**
 * A control surface's hinge.
 */
export class SurfaceDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The direction of its hinge line, of length 1, about which a positive angle turns it by the
     * right-hand rule.
     */
    readonly axis: Float64Array;
    /**
     * A point on its hinge line.
     */
    readonly hinge: Float64Array;
    /**
     * Its place in the airframe file, from 0, which is also its place in the state.
     */
    readonly index: number;
    /**
     * Its lowest and highest angle.
     */
    readonly limits: Float64Array;
    /**
     * What the file calls it.
     */
    readonly name: string;
}

/**
 * One half of a wing, or the whole of one that is not mirrored.
 */
export class WingDrawing {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The outline of its section, in chords: two numbers a point, aft and up.
     */
    readonly section: Float64Array;
    /**
     * Its strips, root to tip.
     */
    readonly strips: StripDrawing[];
}

/**
 * The shape of the airframe a scenario names, from the text of both files.
 *
 * # Errors
 *
 * Throws a `ConfigError` if either text is malformed.
 */
export function airframe_drawing(scenario_toml: string, airframe_toml: string, terrain?: Uint8Array | number[] | null): AirframeDrawing;

/**
 * The airframe file a scenario names, relative to the scenario's own file.
 *
 * # Errors
 *
 * Throws a `ConfigError` if the scenario is malformed.
 */
export function airframe_file(scenario_toml: string): string;

/**
 * The name of the aircraft in an airframe file.
 *
 * # Errors
 *
 * Throws a `ConfigError` if the file is malformed.
 */
export function airframe_name(airframe_toml: string): string;

/**
 * The ground in the contents of a `terrain` file, with the start on it, `north_m` and `east_m` of its
 * southwest corner: what a flight over flat ground sees in the distance.
 *
 * # Errors
 *
 * Throws a `ConfigError` if it is no terrain file, or the start is not on it.
 */
export function landscape(terrain: Uint8Array | number[], north_m: number, east_m: number): Landscape;

/**
 * What a row of `loading` holds: the numbers for rotors, for each the rings and the sectors of its
 * disk, and the strips of the main wing.
 */
export function loading_shape(): Uint32Array;

/**
 * What is around a flight, from the text of its file and of the airframe file it names.
 *
 * # Errors
 *
 * As [`airframe_drawing`].
 */
export function scenery(scenario_toml: string, airframe_toml: string, terrain?: Uint8Array | number[] | null): Scenery;

/**
 * The names of the snapshot's fields, in order.
 */
export function snapshot_fields(): string[];

/**
 * The names of the telemetry's fields, in order.
 */
export function telemetry_fields(): string[];

/**
 * The terrain file a scenario names, relative to the scenario's own file, if it names one.
 */
export function terrain_file(scenario_toml: string): string | undefined;

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_airframedrawing_free: (a: number, b: number) => void;
    readonly __wbg_fuselagedrawing_free: (a: number, b: number) => void;
    readonly __wbg_landscape_free: (a: number, b: number) => void;
    readonly __wbg_propellerdrawing_free: (a: number, b: number) => void;
    readonly __wbg_rotordrawing_free: (a: number, b: number) => void;
    readonly __wbg_scenery_free: (a: number, b: number) => void;
    readonly __wbg_sim_free: (a: number, b: number) => void;
    readonly __wbg_stripdrawing_free: (a: number, b: number) => void;
    readonly __wbg_surfacedrawing_free: (a: number, b: number) => void;
    readonly __wbg_wingdrawing_free: (a: number, b: number) => void;
    readonly airframe_drawing: (a: number, b: number, c: number, d: number, e: number, f: number) => [number, number, number];
    readonly airframe_file: (a: number, b: number) => [number, number, number, number];
    readonly airframe_name: (a: number, b: number) => [number, number, number, number];
    readonly airframedrawing_arm_width: (a: number) => number;
    readonly airframedrawing_battery: (a: number) => [number, number];
    readonly airframedrawing_body: (a: number) => [number, number];
    readonly airframedrawing_center_of_pressure: (a: number) => [number, number];
    readonly airframedrawing_color: (a: number) => [number, number];
    readonly airframedrawing_frame_material: (a: number) => [number, number];
    readonly airframedrawing_fuselages: (a: number) => [number, number];
    readonly airframedrawing_landing_gear: (a: number) => [number, number];
    readonly airframedrawing_landing_gear_height: (a: number) => [number, number];
    readonly airframedrawing_mass: (a: number) => number;
    readonly airframedrawing_model: (a: number) => [number, number];
    readonly airframedrawing_motor_diameter: (a: number) => number;
    readonly airframedrawing_motor_height: (a: number) => number;
    readonly airframedrawing_propellers: (a: number) => [number, number];
    readonly airframedrawing_reference: (a: number) => [number, number];
    readonly airframedrawing_surfaces: (a: number) => [number, number];
    readonly airframedrawing_wings: (a: number) => [number, number];
    readonly fuselagedrawing_sections: (a: number) => [number, number];
    readonly landscape: (a: number, b: number, c: number, d: number) => [number, number, number];
    readonly landscape_heights: (a: number) => [number, number];
    readonly landscape_points: (a: number) => [number, number];
    readonly landscape_southwest: (a: number) => [number, number];
    readonly landscape_spacing: (a: number) => number;
    readonly loading_shape: () => [number, number];
    readonly propellerdrawing_blades: (a: number) => number;
    readonly propellerdrawing_radius: (a: number) => number;
    readonly propellerdrawing_rotors: (a: number) => [number, number];
    readonly propellerdrawing_section: (a: number) => [number, number];
    readonly propellerdrawing_stations: (a: number) => [number, number];
    readonly rotordrawing_axis: (a: number) => [number, number];
    readonly rotordrawing_hub: (a: number) => [number, number];
    readonly rotordrawing_index: (a: number) => number;
    readonly rotordrawing_spin: (a: number) => [number, number];
    readonly scenery: (a: number, b: number, c: number, d: number, e: number, f: number) => [number, number, number];
    readonly scenery_battery: (a: number) => [number, number];
    readonly scenery_gusts: (a: number) => [number, number];
    readonly scenery_kinds: (a: number) => [number, number];
    readonly scenery_load: (a: number) => [number, number];
    readonly scenery_rise: (a: number) => [number, number];
    readonly scenery_rope: (a: number) => [number, number];
    readonly scenery_solids: (a: number) => [number, number];
    readonly scenery_take_terrain: (a: number) => number;
    readonly scenery_wind: (a: number) => [number, number];
    readonly sim_command: (a: number, b: number, c: number, d: number, e: number, f: number, g: number) => [number, number];
    readonly sim_drive: (a: number, b: number, c: number, d: number, e: number) => [number, number];
    readonly sim_finished: (a: number) => number;
    readonly sim_length: (a: number) => number;
    readonly sim_loading: (a: number) => number;
    readonly sim_new: (a: number, b: number, c: number, d: number, e: number, f: bigint, g: number, h: number, i: number, j: number) => [number, number, number];
    readonly sim_run_log: (a: number) => [number, number, number, number];
    readonly sim_seed: (a: number) => bigint;
    readonly sim_snapshot_ptr: (a: number) => number;
    readonly sim_state_hash: (a: number) => [number, number];
    readonly sim_step: (a: number, b: number) => [number, number, number];
    readonly sim_telemetry_ptr: (a: number) => number;
    readonly sim_touchdown_speed: (a: number) => [number, number];
    readonly snapshot_fields: () => [number, number];
    readonly stripdrawing_ends: (a: number) => [number, number];
    readonly stripdrawing_hinge: (a: number) => [number, number];
    readonly stripdrawing_surface: (a: number) => number;
    readonly surfacedrawing_axis: (a: number) => [number, number];
    readonly surfacedrawing_hinge: (a: number) => [number, number];
    readonly surfacedrawing_index: (a: number) => number;
    readonly surfacedrawing_limits: (a: number) => [number, number];
    readonly surfacedrawing_name: (a: number) => [number, number];
    readonly telemetry_fields: () => [number, number];
    readonly terrain_file: (a: number, b: number) => [number, number];
    readonly wingdrawing_section: (a: number) => [number, number];
    readonly wingdrawing_strips: (a: number) => [number, number];
    readonly __wbindgen_externrefs: WebAssembly.Table;
    readonly __wbindgen_malloc: (a: number, b: number) => number;
    readonly __wbindgen_realloc: (a: number, b: number, c: number, d: number) => number;
    readonly __wbindgen_free: (a: number, b: number, c: number) => void;
    readonly __externref_table_dealloc: (a: number) => void;
    readonly __externref_drop_slice: (a: number, b: number) => void;
    readonly __wbindgen_start: () => void;
}

export type SyncInitInput = BufferSource | WebAssembly.Module;

/**
 * Instantiates the given `module`, which can either be bytes or
 * a precompiled `WebAssembly.Module`.
 *
 * @param {{ module: SyncInitInput }} module - Passing `SyncInitInput` directly is deprecated.
 *
 * @returns {InitOutput}
 */
export function initSync(module: { module: SyncInitInput } | SyncInitInput): InitOutput;

/**
 * If `module_or_path` is {RequestInfo} or {URL}, makes a request and
 * for everything else, calls `WebAssembly.instantiate` directly.
 *
 * @param {{ module_or_path: InitInput | Promise<InitInput> }} module_or_path - Passing `InitInput` directly is deprecated.
 *
 * @returns {Promise<InitOutput>}
 */
export default function __wbg_init (module_or_path?: { module_or_path: InitInput | Promise<InitInput> } | InitInput | Promise<InitInput>): Promise<InitOutput>;
