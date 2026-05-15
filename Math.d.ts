/**
 * @zakkster/lite-math
 * Zero-GC 3D transform math — `quat` (4 floats) + `mat4` (16 floats).
 *
 * Conventions:
 *   - Quaternion layout: `[x, y, z, w]` (Hamilton, w-last)
 *   - Matrix layout:     `Float32Array(16)`, column-major (WebGL / WebGPU)
 *   - Composition order: `mat4.compose(out, position, rotation, scale)`
 *     producing T * R * S (matches three.js's `Matrix4.compose`).
 */

export type Quat = Float32Array;
export type Mat4 = Float32Array;
/** `[x, y, z]` translation or scale vector. */
export type Vec3 = Float32Array;

// =============================================================================
// QUATERNIONS
// =============================================================================

export const quat: {
    /** Allocates a new quaternion `[x, y, z, w]`. Defaults to identity `(0,0,0,1)`. */
    create(x?: number, y?: number, z?: number, w?: number): Quat;

    /** Allocates a copy of `a`. */
    clone(a: Quat): Quat;

    /** Copies `a` into `out`. Returns `out`. */
    copy(out: Quat, a: Quat): Quat;

    /** Writes explicit `(x, y, z, w)` components into `out`. */
    set(out: Quat, x: number, y: number, z: number, w: number): Quat;

    /** Identity rotation `(0, 0, 0, 1)`. */
    identity(out: Quat): Quat;

    /** `out = a * b` (Hamilton product). Safe when `out` aliases `a` or `b`. */
    multiply(out: Quat, a: Quat, b: Quat): Quat;

    /** Normalizes `a` into `out`. Returns identity if `a` has zero length. */
    normalize(out: Quat, a: Quat): Quat;

    /** Dot product of two quaternions. Useful for measuring angle between rotations. */
    dot(a: Quat, b: Quat): number;

    /**
     * Conjugate: `(-x, -y, -z, w)`. For a *unit* quaternion this is the
     * rotational inverse — cheaper than a full `invert`. Safe when `out === a`.
     */
    conjugate(out: Quat, a: Quat): Quat;

    /**
     * Spherical Linear Interpolation along the shortest arc between `a` and `b`.
     * Falls back to a normalized lerp when the rotations are nearly parallel.
     * Safe when `out` aliases `a` or `b`.
     * @param t in [0, 1]
     */
    slerp(out: Quat, a: Quat, b: Quat, t: number): Quat;

    /**
     * Builds a unit quaternion from Euler angles in YXZ order (yaw-pitch-roll):
     * applying `(x, y, z)` is equivalent to rotating by `y` (yaw) then `x`
     * (pitch) then `z` (roll). Angles in radians.
     */
    fromEuler(out: Quat, x: number, y: number, z: number): Quat;
};

// =============================================================================
// MAT4
// =============================================================================

export const mat4: {
    /** Allocates a new identity matrix. */
    create(): Mat4;

    /** Allocates a copy of `a`. */
    clone(a: Mat4): Mat4;

    /** Copies `a` into `out`. Returns `out`. */
    copy(out: Mat4, a: Mat4): Mat4;

    /** Writes the identity matrix into `out`. */
    identity(out: Mat4): Mat4;

    /** `out = a * b`. Safe when `out` aliases `a` or `b`. */
    multiply(out: Mat4, a: Mat4, b: Mat4): Mat4;

    /**
     * Inverts a 4×4 matrix. Returns `null` if the matrix is singular
     * (determinant zero); on success returns `out`.
     */
    invert(out: Mat4, a: Mat4): Mat4 | null;

    /** Writes the pure rotation matrix represented by quaternion `q` into `out`. */
    fromQuat(out: Mat4, q: Quat): Mat4;

    /**
     * Composes a transform from translation, rotation, scale — producing
     * `T * R * S`. Matches the parameter order of three.js `Matrix4.compose`.
     *
     * @param pos   `[x, y, z]` translation
     * @param rot   `[x, y, z, w]` unit quaternion
     * @param scale `[x, y, z]` non-uniform scale
     */
    compose(out: Mat4, pos: Vec3, rot: Quat, scale: Vec3): Mat4;
};
