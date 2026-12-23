/* tslint:disable */
/* eslint-disable */

/**
 * A scenario in flight, with a copy of its state for JavaScript to read in place.
 */
export class Sim {
    free(): void;
    [Symbol.dispose](): void;
    /**
     * True at the scenario's end.
     */
    finished(): boolean;
    /**
     * Starts a scenario from the text of its file and of the airframe file it names
     * (`airframe_file` says which).
     *
     * # Errors
     *
     * Throws a `ConfigError` if either text is malformed or the airframe is not a quadrotor, and
     * a `SimulationError` if the vehicle cannot be built or trimmed in hover.
     */
    constructor(scenario_toml: string, airframe_toml: string);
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
     * snapshot, and returns how many were flown. Allocates nothing.
     *
     * # Errors
     *
     * Throws a `NumericalError` naming the quantity if the state stops being finite; the
     * snapshot then shows the state at that tick.
     */
    step(ticks: number): number;
}

/**
 * The airframe file a scenario names, relative to the scenario's own file.
 *
 * # Errors
 *
 * Throws a `ConfigError` if the scenario is malformed.
 */
export function airframe_file(scenario_toml: string): string;

/**
 * The names of the snapshot's fields, in order.
 */
export function snapshot_fields(): string[];

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_sim_free: (a: number, b: number) => void;
    readonly airframe_file: (a: number, b: number) => [number, number, number, number];
    readonly sim_finished: (a: number) => number;
    readonly sim_new: (a: number, b: number, c: number, d: number) => [number, number, number];
    readonly sim_snapshot_ptr: (a: number) => number;
    readonly sim_state_hash: (a: number) => [number, number];
    readonly sim_step: (a: number, b: number) => [number, number, number];
    readonly snapshot_fields: () => [number, number];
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
