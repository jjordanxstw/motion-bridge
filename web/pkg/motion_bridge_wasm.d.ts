/* tslint:disable */
/* eslint-disable */

/**
 * A finished conversion, as seen from JavaScript.
 */
export class Conversion {
    private constructor();
    free(): void;
    [Symbol.dispose](): void;
    /**
     * The output file: GLB bytes or BVH text as UTF-8.
     */
    readonly bytes: Uint8Array;
    /**
     * Whether the input file had its own frame rate.
     */
    readonly fileHasFps: boolean;
    /**
     * Frames per second.
     */
    readonly fps: number;
    /**
     * Number of frames.
     */
    readonly frames: number;
    /**
     * The joint names, root first.
     */
    readonly jointNames: string[];
    /**
     * Number of joints.
     */
    readonly joints: number;
    /**
     * For joint positions, the largest distance between the clip's joints
     * and the input, in meters; otherwise `undefined`.
     */
    readonly maxPositionError: number | undefined;
}

/**
 * Converts a `.npy` or `.npz` file to GLB or BVH.
 *
 * - `input`: `"smpl"` or `"joints"`;
 * - `output`: `"glb"` or `"bvh"`;
 * - `up`: `"y"` or `"z"`;
 * - `layout`: `""` (follow the input), `"smpl24"` or `"body22"`;
 * - `joint_names`: `""` (keep SMPL names), `"mixamo"` or `"unreal"`;
 * - `fps`: the frame rate, or `undefined` to use the file's or 20.
 *
 * # Errors
 *
 * Throws an `Error` with a message if an option is invalid or the file
 * cannot be converted.
 */
export function convert(bytes: Uint8Array | number[], input: string, output: string, up: string, layout: string, joint_names: string, fps?: number | null): Conversion;

/**
 * Returns the version of motion-bridge.
 */
export function version(): string;

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_conversion_free: (a: number, b: number) => void;
    readonly conversion_bytes: (a: number) => [number, number];
    readonly conversion_fileHasFps: (a: number) => number;
    readonly conversion_fps: (a: number) => number;
    readonly conversion_frames: (a: number) => number;
    readonly conversion_jointNames: (a: number) => [number, number];
    readonly conversion_joints: (a: number) => number;
    readonly conversion_maxPositionError: (a: number) => [number, number];
    readonly convert: (a: number, b: number, c: number, d: number, e: number, f: number, g: number, h: number, i: number, j: number, k: number, l: number, m: number, n: number) => [number, number, number];
    readonly version: () => [number, number];
    readonly __wbindgen_externrefs: WebAssembly.Table;
    readonly __wbindgen_free: (a: number, b: number, c: number) => void;
    readonly __externref_drop_slice: (a: number, b: number) => void;
    readonly __wbindgen_malloc: (a: number, b: number) => number;
    readonly __wbindgen_realloc: (a: number, b: number, c: number, d: number) => number;
    readonly __externref_table_dealloc: (a: number) => void;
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
