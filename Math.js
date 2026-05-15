/**
 * @zakkster/lite-math — Zero-GC 3D Transform Math (mat4 + quat)
 *
 * Two namespaces — `quat` (4-float quaternion) and `mat4` (16-float
 * column-major matrix) — over plain `Float32Array` buffers. Every operation
 * that returns a math object writes into a caller-provided `out` buffer.
 * The only allocators are `create()` and `clone()` — call them at startup,
 * never in the per-frame loop.
 *
 * Conventions:
 *   - Quaternion layout: `[x, y, z, w]` (Hamilton, w-last)
 *   - Matrix layout:     `Float32Array(16)`, column-major (WebGL / WebGPU)
 *   - Composition order: `mat4.compose(out, position, rotation, scale)`
 *     producing T * R * S — equivalent to three.js's `Matrix4.compose`.
 *
 * Operations are fully unrolled (no `.fill`, no loops, no helper calls
 * across the C++ boundary) for V8/JSC inline optimization.
 *
 * @license MIT
 * @author Zahary Shinikchiev
 */

// =============================================================================
// QUATERNIONS
// =============================================================================

export const quat = {
    /**
     * Allocates a new quaternion `[x, y, z, w]`. Defaults to identity.
     * Call at setup, not in the hot loop.
     * @param {number} [x=0]
     * @param {number} [y=0]
     * @param {number} [z=0]
     * @param {number} [w=1]
     * @returns {Float32Array} length 4
     */
    create(x = 0, y = 0, z = 0, w = 1) {
        const out = new Float32Array(4);
        out[0] = x;
        out[1] = y;
        out[2] = z;
        out[3] = w;
        return out;
    },

    /**
     * Allocates a copy of `a`. Call at setup, not in the hot loop.
     * @param {Float32Array} a
     * @returns {Float32Array} length 4
     */
    clone(a) {
        const out = new Float32Array(4);
        out[0] = a[0];
        out[1] = a[1];
        out[2] = a[2];
        out[3] = a[3];
        return out;
    },

    /**
     * Copies `a` into `out`. Bypasses `Float32Array.prototype.set` to avoid
     * the C++ boundary for a 4-element copy.
     * @param {Float32Array} out
     * @param {Float32Array} a
     * @returns {Float32Array} `out`
     */
    copy(out, a) {
        out[0] = a[0];
        out[1] = a[1];
        out[2] = a[2];
        out[3] = a[3];
        return out;
    },

    /**
     * Writes explicit components into `out`.
     * @param {Float32Array} out
     * @returns {Float32Array} `out`
     */
    set(out, x, y, z, w) {
        out[0] = x;
        out[1] = y;
        out[2] = z;
        out[3] = w;
        return out;
    },

    /** Identity quaternion `(0, 0, 0, 1)`. */
    identity(out) {
        out[0] = 0;
        out[1] = 0;
        out[2] = 0;
        out[3] = 1;
        return out;
    },

    /**
     * `out = a * b` (Hamilton product). Equivalent to "first rotate by `b`,
     * then rotate by `a`" when transforming a vector via `quat * v * quat⁻¹`.
     * Safe when `out` aliases `a` or `b`.
     */
    multiply(out, a, b) {
        const ax = a[0], ay = a[1], az = a[2], aw = a[3];
        const bx = b[0], by = b[1], bz = b[2], bw = b[3];

        out[0] = ax * bw + aw * bx + ay * bz - az * by;
        out[1] = ay * bw + aw * by + az * bx - ax * bz;
        out[2] = az * bw + aw * bz + ax * by - ay * bx;
        out[3] = aw * bw - ax * bx - ay * by - az * bz;
        return out;
    },

    /**
     * Normalizes `a` into `out`. Returns identity if `a` has zero length.
     * Safe when `out === a`.
     */
    normalize(out, a) {
        const x = a[0], y = a[1], z = a[2], w = a[3];
        const lenSq = x * x + y * y + z * z + w * w;
        if (lenSq > 0) {
            const invLen = 1 / Math.sqrt(lenSq);
            out[0] = x * invLen;
            out[1] = y * invLen;
            out[2] = z * invLen;
            out[3] = w * invLen;
        } else {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            out[3] = 1;
        }
        return out;
    },

    /**
     * Dot product. Useful for measuring angle between rotations.
     */
    dot(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    },

    /**
     * Conjugate: `(-x, -y, -z, w)`. For a *unit* quaternion this is the
     * rotational inverse. Safe when `out === a`.
     */
    conjugate(out, a) {
        out[0] = -a[0];
        out[1] = -a[1];
        out[2] = -a[2];
        out[3] = a[3];
        return out;
    },

    /**
     * Spherical Linear Interpolation along the shortest arc between `a` and `b`.
     * Falls back to a normalized lerp when the rotations are nearly parallel.
     * Safe when `out` aliases `a` or `b`.
     * @param {number} t in [0, 1]
     */
    slerp(out, a, b, t) {
        const ax = a[0], ay = a[1], az = a[2], aw = a[3];
        let bx = b[0], by = b[1], bz = b[2], bw = b[3];

        let cosHalfTheta = ax * bx + ay * by + az * bz + aw * bw;

        // Take the short way around.
        if (cosHalfTheta < 0) {
            cosHalfTheta = -cosHalfTheta;
            bx = -bx;
            by = -by;
            bz = -bz;
            bw = -bw;
        }

        // Near-parallel: lerp + normalize is faster and numerically stable.
        if (cosHalfTheta >= 0.9995) {
            out[0] = ax + t * (bx - ax);
            out[1] = ay + t * (by - ay);
            out[2] = az + t * (bz - az);
            out[3] = aw + t * (bw - aw);

            const lenSq = out[0] * out[0] + out[1] * out[1]
                        + out[2] * out[2] + out[3] * out[3];
            if (lenSq > 0) {
                const inv = 1 / Math.sqrt(lenSq);
                out[0] *= inv;
                out[1] *= inv;
                out[2] *= inv;
                out[3] *= inv;
            }
            return out;
        }

        const halfTheta = Math.acos(cosHalfTheta);
        const sinHalfTheta = Math.sqrt(1.0 - cosHalfTheta * cosHalfTheta);

        // Degenerate: sin near zero. Fall back to average.
        if (Math.abs(sinHalfTheta) < 0.001) {
            out[0] = ax * 0.5 + bx * 0.5;
            out[1] = ay * 0.5 + by * 0.5;
            out[2] = az * 0.5 + bz * 0.5;
            out[3] = aw * 0.5 + bw * 0.5;
            return out;
        }

        const ratioA = Math.sin((1 - t) * halfTheta) / sinHalfTheta;
        const ratioB = Math.sin(t * halfTheta) / sinHalfTheta;

        out[0] = ax * ratioA + bx * ratioB;
        out[1] = ay * ratioA + by * ratioB;
        out[2] = az * ratioA + bz * ratioB;
        out[3] = aw * ratioA + bw * ratioB;
        return out;
    },

    /**
     * Builds a unit quaternion from Euler angles in YXZ order (yaw-pitch-roll):
     * applying `(x, y, z)` is equivalent to rotating by `y` (yaw) then `x`
     * (pitch) then `z` (roll). All angles in radians.
     */
    fromEuler(out, x, y, z) {
        const halfX = x * 0.5;
        const halfY = y * 0.5;
        const halfZ = z * 0.5;

        const sx = Math.sin(halfX), cx = Math.cos(halfX);
        const sy = Math.sin(halfY), cy = Math.cos(halfY);
        const sz = Math.sin(halfZ), cz = Math.cos(halfZ);

        out[0] = sx * cy * cz + cx * sy * sz;
        out[1] = cx * sy * cz - sx * cy * sz;
        out[2] = cx * cy * sz - sx * sy * cz;
        out[3] = cx * cy * cz + sx * sy * sz;
        return out;
    }
};

// =============================================================================
// MAT4
// =============================================================================

// Shared template for fast memcpy-style identity creation.
const _IDENTITY_M4 = new Float32Array([
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
]);

export const mat4 = {
    /**
     * Allocates a new identity matrix. Uses V8's fast typed-array memcpy via
     * the `new Float32Array(typedArray)` constructor — avoids the
     * zero-init + per-cell-write that `identity(create())` would cost.
     * Call at setup, not in the hot loop.
     */
    create() {
        return new Float32Array(_IDENTITY_M4);
    },

    /** Allocates a copy of `a`. Call at setup, not in the hot loop. */
    clone(a) {
        return new Float32Array(a);
    },

    /** Copies `a` into `out`. Bypasses `.set()` for inline-optimization. */
    copy(out, a) {
        out[0]  = a[0];  out[1]  = a[1];  out[2]  = a[2];  out[3]  = a[3];
        out[4]  = a[4];  out[5]  = a[5];  out[6]  = a[6];  out[7]  = a[7];
        out[8]  = a[8];  out[9]  = a[9];  out[10] = a[10]; out[11] = a[11];
        out[12] = a[12]; out[13] = a[13]; out[14] = a[14]; out[15] = a[15];
        return out;
    },

    /** Writes the identity matrix into `out`. Fully unrolled. */
    identity(out) {
        out[0]  = 1; out[1]  = 0; out[2]  = 0; out[3]  = 0;
        out[4]  = 0; out[5]  = 1; out[6]  = 0; out[7]  = 0;
        out[8]  = 0; out[9]  = 0; out[10] = 1; out[11] = 0;
        out[12] = 0; out[13] = 0; out[14] = 0; out[15] = 1;
        return out;
    },

    /**
     * `out = a * b` — column-major matrix multiply. Safe when `out`
     * aliases `a` or `b`.
     */
    multiply(out, a, b) {
        const a00 = a[0],  a01 = a[1],  a02 = a[2],  a03 = a[3];
        const a10 = a[4],  a11 = a[5],  a12 = a[6],  a13 = a[7];
        const a20 = a[8],  a21 = a[9],  a22 = a[10], a23 = a[11];
        const a30 = a[12], a31 = a[13], a32 = a[14], a33 = a[15];

        let b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3];
        out[0] = b0 * a00 + b1 * a10 + b2 * a20 + b3 * a30;
        out[1] = b0 * a01 + b1 * a11 + b2 * a21 + b3 * a31;
        out[2] = b0 * a02 + b1 * a12 + b2 * a22 + b3 * a32;
        out[3] = b0 * a03 + b1 * a13 + b2 * a23 + b3 * a33;

        b0 = b[4]; b1 = b[5]; b2 = b[6]; b3 = b[7];
        out[4] = b0 * a00 + b1 * a10 + b2 * a20 + b3 * a30;
        out[5] = b0 * a01 + b1 * a11 + b2 * a21 + b3 * a31;
        out[6] = b0 * a02 + b1 * a12 + b2 * a22 + b3 * a32;
        out[7] = b0 * a03 + b1 * a13 + b2 * a23 + b3 * a33;

        b0 = b[8]; b1 = b[9]; b2 = b[10]; b3 = b[11];
        out[8]  = b0 * a00 + b1 * a10 + b2 * a20 + b3 * a30;
        out[9]  = b0 * a01 + b1 * a11 + b2 * a21 + b3 * a31;
        out[10] = b0 * a02 + b1 * a12 + b2 * a22 + b3 * a32;
        out[11] = b0 * a03 + b1 * a13 + b2 * a23 + b3 * a33;

        b0 = b[12]; b1 = b[13]; b2 = b[14]; b3 = b[15];
        out[12] = b0 * a00 + b1 * a10 + b2 * a20 + b3 * a30;
        out[13] = b0 * a01 + b1 * a11 + b2 * a21 + b3 * a31;
        out[14] = b0 * a02 + b1 * a12 + b2 * a22 + b3 * a32;
        out[15] = b0 * a03 + b1 * a13 + b2 * a23 + b3 * a33;
        return out;
    },

    /**
     * Inverts a 4×4 matrix. Critical for view-from-camera (`view = inv(world)`)
     * and screen-to-world ray construction. Returns `null` if the matrix is
     * singular (determinant zero); on success returns `out`.
     */
    invert(out, a) {
        const a00 = a[0],  a01 = a[1],  a02 = a[2],  a03 = a[3];
        const a10 = a[4],  a11 = a[5],  a12 = a[6],  a13 = a[7];
        const a20 = a[8],  a21 = a[9],  a22 = a[10], a23 = a[11];
        const a30 = a[12], a31 = a[13], a32 = a[14], a33 = a[15];

        const b00 = a00 * a11 - a01 * a10;
        const b01 = a00 * a12 - a02 * a10;
        const b02 = a00 * a13 - a03 * a10;
        const b03 = a01 * a12 - a02 * a11;
        const b04 = a01 * a13 - a03 * a11;
        const b05 = a02 * a13 - a03 * a12;
        const b06 = a20 * a31 - a21 * a30;
        const b07 = a20 * a32 - a22 * a30;
        const b08 = a20 * a33 - a23 * a30;
        const b09 = a21 * a32 - a22 * a31;
        const b10 = a21 * a33 - a23 * a31;
        const b11 = a22 * a33 - a23 * a32;

        let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;

        if (!det) return null;
        det = 1.0 / det;

        out[0]  = (a11 * b11 - a12 * b10 + a13 * b09) * det;
        out[1]  = (a02 * b10 - a01 * b11 - a03 * b09) * det;
        out[2]  = (a31 * b05 - a32 * b04 + a33 * b03) * det;
        out[3]  = (a22 * b04 - a21 * b05 - a23 * b03) * det;
        out[4]  = (a12 * b08 - a10 * b11 - a13 * b07) * det;
        out[5]  = (a00 * b11 - a02 * b08 + a03 * b07) * det;
        out[6]  = (a32 * b02 - a30 * b05 - a33 * b01) * det;
        out[7]  = (a20 * b05 - a22 * b02 + a23 * b01) * det;
        out[8]  = (a10 * b10 - a11 * b08 + a13 * b06) * det;
        out[9]  = (a01 * b08 - a00 * b10 - a03 * b06) * det;
        out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
        out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
        out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
        out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
        out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
        out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;

        return out;
    },

    /** Writes the pure rotation matrix represented by quaternion `q` into `out`. */
    fromQuat(out, q) {
        const x = q[0], y = q[1], z = q[2], w = q[3];
        const x2 = x + x, y2 = y + y, z2 = z + z;
        const xx = x * x2, yx = y * x2, yy = y * y2;
        const zx = z * x2, zy = z * y2, zz = z * z2;
        const wx = w * x2, wy = w * y2, wz = w * z2;

        out[0] = 1 - yy - zz;
        out[1] = yx + wz;
        out[2] = zx - wy;
        out[3] = 0;

        out[4] = yx - wz;
        out[5] = 1 - xx - zz;
        out[6] = zy + wx;
        out[7] = 0;

        out[8]  = zx + wy;
        out[9]  = zy - wx;
        out[10] = 1 - xx - yy;
        out[11] = 0;

        out[12] = 0;
        out[13] = 0;
        out[14] = 0;
        out[15] = 1;
        return out;
    },

    /**
     * Composes a transform matrix from translation, rotation, scale —
     * producing `T * R * S` (apply scale, then rotation, then translation).
     * Matches the parameter order of three.js `Matrix4.compose`.
     *
     * @param {Float32Array} pos   `[x, y, z]` translation
     * @param {Float32Array} rot   `[x, y, z, w]` unit quaternion
     * @param {Float32Array} scale `[x, y, z]` non-uniform scale
     */
    compose(out, pos, rot, scale) {
        const x = rot[0], y = rot[1], z = rot[2], w = rot[3];
        const x2 = x + x, y2 = y + y, z2 = z + z;

        const xx = x * x2, xy = x * y2, xz = x * z2;
        const yy = y * y2, yz = y * z2, zz = z * z2;
        const wx = w * x2, wy = w * y2, wz = w * z2;

        const sx = scale[0], sy = scale[1], sz = scale[2];

        out[0] = (1 - (yy + zz)) * sx;
        out[1] = (xy + wz) * sx;
        out[2] = (xz - wy) * sx;
        out[3] = 0;

        out[4] = (xy - wz) * sy;
        out[5] = (1 - (xx + zz)) * sy;
        out[6] = (yz + wx) * sy;
        out[7] = 0;

        out[8]  = (xz + wy) * sz;
        out[9]  = (yz - wx) * sz;
        out[10] = (1 - (xx + yy)) * sz;
        out[11] = 0;

        out[12] = pos[0];
        out[13] = pos[1];
        out[14] = pos[2];
        out[15] = 1;
        return out;
    }
};
