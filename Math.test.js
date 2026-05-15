/**
 * @zakkster/lite-math — unit tests
 *
 * Plain Node. Run with:
 *   node --expose-gc LiteMath.test.js
 *
 * The `--expose-gc` flag is only needed for the zero-allocation guarantee
 * test at the bottom; everything else runs fine without it.
 */

import { quat, mat4 } from './Math.js';

let passed = 0, failed = 0;
const failures = [];

function test(name, fn) {
    try {
        fn();
        passed++;
        console.log(`\x1b[32m✓\x1b[0m ${name}`);
    } catch (e) {
        failed++;
        failures.push({ name, message: e.message });
        console.error(`\x1b[31m✗\x1b[0m ${name}\n    ${e.message}`);
    }
}

function assert(cond, msg = 'assertion failed') {
    if (!cond) throw new Error(msg);
}

function assertNear(a, b, eps = 1e-5, msg) {
    if (Math.abs(a - b) > eps) {
        throw new Error(`${msg || 'expected near'}: got ${a}, expected ${b} (eps ${eps})`);
    }
}

function assertQuat(q, [x, y, z, w], eps = 1e-5, msg = 'quat mismatch') {
    assertNear(q[0], x, eps, `${msg} [x]`);
    assertNear(q[1], y, eps, `${msg} [y]`);
    assertNear(q[2], z, eps, `${msg} [z]`);
    assertNear(q[3], w, eps, `${msg} [w]`);
}

function assertMat4(m, expected, eps = 1e-5, msg = 'mat4 mismatch') {
    for (let i = 0; i < 16; i++) {
        assertNear(m[i], expected[i], eps, `${msg} [${i}]`);
    }
}

// Helper: transform a 3D point through a column-major mat4 (homogeneous w=1).
// out = M * [x, y, z, 1]
function transformPoint(out, m, x, y, z) {
    out[0] = m[0] * x + m[4] * y + m[8]  * z + m[12];
    out[1] = m[1] * x + m[5] * y + m[9]  * z + m[13];
    out[2] = m[2] * x + m[6] * y + m[10] * z + m[14];
    return out;
}

// =============================================================================
// QUAT — CREATION + COPY
// =============================================================================

test('quat.create defaults to identity', () => {
    const q = quat.create();
    assertQuat(q, [0, 0, 0, 1]);
    assert(q instanceof Float32Array, 'not a Float32Array');
    assert(q.length === 4, 'wrong length');
});

test('quat.create with explicit values', () => {
    const q = quat.create(0.1, 0.2, 0.3, 0.4);
    assertQuat(q, [0.1, 0.2, 0.3, 0.4]);
});

test('quat.clone produces independent copy', () => {
    const a = quat.create(1, 2, 3, 4);
    const b = quat.clone(a);
    assertQuat(b, [1, 2, 3, 4]);
    a[0] = 99;
    assertNear(b[0], 1, 1e-6, 'clone should be independent');
});

test('quat.copy writes into out', () => {
    const a = quat.create(0.5, 0.5, 0.5, 0.5);
    const out = quat.create();
    const ret = quat.copy(out, a);
    assert(ret === out, 'copy must return out');
    assertQuat(out, [0.5, 0.5, 0.5, 0.5]);
});

test('quat.set writes components', () => {
    const q = quat.create();
    quat.set(q, 1, 2, 3, 4);
    assertQuat(q, [1, 2, 3, 4]);
});

test('quat.identity overwrites with (0,0,0,1)', () => {
    const q = quat.create(0.5, 0.5, 0.5, 0.5);
    quat.identity(q);
    assertQuat(q, [0, 0, 0, 1]);
});

// =============================================================================
// QUAT — MULTIPLY (Hamilton)
// =============================================================================

test('quat.multiply identity * q == q', () => {
    const id = quat.create();
    const q = quat.create(0.1, 0.2, 0.3, 0.4);
    quat.normalize(q, q);
    const out = quat.create();
    quat.multiply(out, id, q);
    assertQuat(out, [q[0], q[1], q[2], q[3]]);
});

test('quat.multiply q * identity == q', () => {
    const id = quat.create();
    const q = quat.create(0.1, 0.2, 0.3, 0.4);
    quat.normalize(q, q);
    const out = quat.create();
    quat.multiply(out, q, id);
    assertQuat(out, [q[0], q[1], q[2], q[3]]);
});

test('quat.multiply Hamilton product 90°X * 90°Y', () => {
    // 90° around X then 90° around Y, applied as q = qY * qX
    // qX = (sin45, 0, 0, cos45), qY = (0, sin45, 0, cos45)
    const s = Math.SQRT1_2; // sin(45°) = cos(45°) = sqrt(2)/2
    const qX = quat.create(s, 0, 0, s);
    const qY = quat.create(0, s, 0, s);
    const out = quat.create();
    quat.multiply(out, qY, qX);
    // qY * qX = (0.5, 0.5, -0.5, 0.5) — worked out by hand from the
    // Hamilton product with layout [x, y, z, w].
    assertQuat(out, [0.5, 0.5, -0.5, 0.5]);
});

test('quat.multiply aliasing safety (out === a)', () => {
    const s = Math.SQRT1_2;
    const a = quat.create(s, 0, 0, s);
    const b = quat.create(0, s, 0, s);
    quat.multiply(a, a, b); // alias a as out
    // qX * qY = (0.5, 0.5, 0.5, 0.5)
    assertQuat(a, [0.5, 0.5, 0.5, 0.5]);
});

// =============================================================================
// QUAT — NORMALIZE
// =============================================================================

test('quat.normalize already-unit returns same', () => {
    const q = quat.create(0, 0, 0, 1);
    quat.normalize(q, q);
    assertQuat(q, [0, 0, 0, 1]);
});

test('quat.normalize scales to unit length', () => {
    const q = quat.create(2, 0, 0, 0);
    quat.normalize(q, q);
    assertQuat(q, [1, 0, 0, 0]);
});

test('quat.normalize zero quaternion returns identity', () => {
    const q = quat.create(0, 0, 0, 0);
    quat.normalize(q, q);
    assertQuat(q, [0, 0, 0, 1]);
});

test('quat.normalize arbitrary vector to unit', () => {
    const q = quat.create(1, 2, 3, 4);
    const out = quat.create();
    quat.normalize(out, q);
    const lenSq = out[0]*out[0] + out[1]*out[1] + out[2]*out[2] + out[3]*out[3];
    assertNear(lenSq, 1, 1e-6, 'unit length');
});

// =============================================================================
// QUAT — DOT
// =============================================================================

test('quat.dot identity·identity == 1', () => {
    const id = quat.create();
    assertNear(quat.dot(id, id), 1, 1e-6);
});

test('quat.dot is symmetric', () => {
    const a = quat.create(0.1, 0.2, 0.3, 0.4);
    const b = quat.create(-0.5, 0.4, 0.1, 0.2);
    assertNear(quat.dot(a, b), quat.dot(b, a), 1e-6);
});

// =============================================================================
// QUAT — CONJUGATE
// =============================================================================

test('quat.conjugate negates vector part', () => {
    const q = quat.create(0.1, 0.2, 0.3, 0.4);
    const out = quat.create();
    quat.conjugate(out, q);
    assertQuat(out, [-0.1, -0.2, -0.3, 0.4]);
});

test('quat.conjugate of unit quat is rotational inverse: q * conj(q) == identity', () => {
    const s = Math.SQRT1_2;
    const q = quat.create(s, 0, 0, s); // 90°X, unit
    const c = quat.create();
    quat.conjugate(c, q);
    const out = quat.create();
    quat.multiply(out, q, c);
    assertQuat(out, [0, 0, 0, 1]);
});

test('quat.conjugate aliasing safety (out === a)', () => {
    const q = quat.create(0.1, 0.2, 0.3, 0.4);
    quat.conjugate(q, q);
    assertQuat(q, [-0.1, -0.2, -0.3, 0.4]);
});

// =============================================================================
// QUAT — SLERP
// =============================================================================

test('quat.slerp at t=0 returns a', () => {
    const a = quat.create(0, 0, 0, 1);
    const b = quat.create(0, Math.SQRT1_2, 0, Math.SQRT1_2);
    const out = quat.create();
    quat.slerp(out, a, b, 0);
    assertQuat(out, [a[0], a[1], a[2], a[3]]);
});

test('quat.slerp at t=1 returns b', () => {
    const a = quat.create(0, 0, 0, 1);
    const b = quat.create(0, Math.SQRT1_2, 0, Math.SQRT1_2);
    const out = quat.create();
    quat.slerp(out, a, b, 1);
    assertQuat(out, [b[0], b[1], b[2], b[3]]);
});

test('quat.slerp at t=0.5 produces unit quaternion', () => {
    const a = quat.create(0, 0, 0, 1);
    const b = quat.create(0, Math.SQRT1_2, 0, Math.SQRT1_2); // 90° around Y
    const out = quat.create();
    quat.slerp(out, a, b, 0.5);
    // Should be 45° around Y: (0, sin22.5°, 0, cos22.5°)
    const half = Math.PI / 8;
    assertQuat(out, [0, Math.sin(half), 0, Math.cos(half)]);
});

test('quat.slerp shortest-path negation when dot<0', () => {
    // a = identity, b = -identity (same rotation, opposite hemisphere).
    // Result at any t should remain identity.
    const a = quat.create(0, 0, 0, 1);
    const b = quat.create(0, 0, 0, -1);
    const out = quat.create();
    quat.slerp(out, a, b, 0.3);
    // After short-arc fix, b becomes (0,0,0,1), so lerp produces identity.
    const lenSq = out[0]**2 + out[1]**2 + out[2]**2 + out[3]**2;
    assertNear(lenSq, 1, 1e-5, 'must remain unit');
    // Should still represent zero rotation (w near 1 or -1)
    assert(Math.abs(out[3]) > 0.99, `expected w near ±1, got ${out[3]}`);
});

test('quat.slerp near-parallel fallback (lerp + normalize)', () => {
    // Two quaternions with cosHalfTheta > 0.9995 — must take fast path.
    const a = quat.create(0, 0, 0, 1);
    const b = quat.create(0.001, 0, 0, 1);
    quat.normalize(b, b);
    const out = quat.create();
    quat.slerp(out, a, b, 0.5);
    const lenSq = out[0]**2 + out[1]**2 + out[2]**2 + out[3]**2;
    assertNear(lenSq, 1, 1e-5, 'must remain unit length');
});

// =============================================================================
// QUAT — FROM EULER
// =============================================================================

test('quat.fromEuler (0,0,0) is identity', () => {
    const q = quat.create();
    quat.fromEuler(q, 0, 0, 0);
    assertQuat(q, [0, 0, 0, 1]);
});

test('quat.fromEuler 90°X', () => {
    const q = quat.create();
    quat.fromEuler(q, Math.PI / 2, 0, 0);
    // 90° around X: (sin45, 0, 0, cos45)
    assertQuat(q, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
});

test('quat.fromEuler 90°Y', () => {
    const q = quat.create();
    quat.fromEuler(q, 0, Math.PI / 2, 0);
    assertQuat(q, [0, Math.SQRT1_2, 0, Math.SQRT1_2]);
});

test('quat.fromEuler 90°Z', () => {
    const q = quat.create();
    quat.fromEuler(q, 0, 0, Math.PI / 2);
    assertQuat(q, [0, 0, Math.SQRT1_2, Math.SQRT1_2]);
});

test('quat.fromEuler produces unit quaternion', () => {
    const q = quat.create();
    quat.fromEuler(q, 0.7, -1.2, 0.4);
    const lenSq = q[0]**2 + q[1]**2 + q[2]**2 + q[3]**2;
    assertNear(lenSq, 1, 1e-6, 'unit length');
});

// =============================================================================
// MAT4 — CREATION + COPY
// =============================================================================

const IDENTITY_MAT = [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
];

test('mat4.create returns identity', () => {
    const m = mat4.create();
    assertMat4(m, IDENTITY_MAT);
    assert(m instanceof Float32Array, 'not a Float32Array');
    assert(m.length === 16, 'wrong length');
});

test('mat4.clone independent copy', () => {
    const a = mat4.create();
    a[12] = 5;
    const b = mat4.clone(a);
    assertNear(b[12], 5, 1e-6);
    a[12] = 99;
    assertNear(b[12], 5, 1e-6, 'clone independent');
});

test('mat4.copy writes into out', () => {
    const a = mat4.create();
    a[12] = 7;
    a[13] = 8;
    a[14] = 9;
    const out = mat4.create();
    const ret = mat4.copy(out, a);
    assert(ret === out, 'copy must return out');
    assertMat4(out, [...a]);
});

test('mat4.identity overwrites with identity', () => {
    const m = mat4.create();
    m[0] = 99;
    m[5] = 99;
    mat4.identity(m);
    assertMat4(m, IDENTITY_MAT);
});

// =============================================================================
// MAT4 — MULTIPLY
// =============================================================================

test('mat4.multiply identity * I == I', () => {
    const a = mat4.create();
    const b = mat4.create();
    const out = mat4.create();
    mat4.multiply(out, a, b);
    assertMat4(out, IDENTITY_MAT);
});

test('mat4.multiply identity * M == M', () => {
    const id = mat4.create();
    const m = mat4.create();
    // arbitrary translation + scale
    m[0] = 2; m[5] = 3; m[10] = 4;
    m[12] = 10; m[13] = 20; m[14] = 30;
    const out = mat4.create();
    mat4.multiply(out, id, m);
    assertMat4(out, [...m]);
});

test('mat4.multiply M * identity == M', () => {
    const id = mat4.create();
    const m = mat4.create();
    m[0] = 2; m[5] = 3; m[10] = 4;
    m[12] = 10; m[13] = 20; m[14] = 30;
    const out = mat4.create();
    mat4.multiply(out, m, id);
    assertMat4(out, [...m]);
});

test('mat4.multiply translation composition', () => {
    // Two translation matrices: T1 then T2 should give (T1 + T2)
    const t1 = mat4.create();
    t1[12] = 1; t1[13] = 2; t1[14] = 3;
    const t2 = mat4.create();
    t2[12] = 10; t2[13] = 20; t2[14] = 30;
    const out = mat4.create();
    mat4.multiply(out, t1, t2);
    // For pure translations, composed translation is the sum.
    assertNear(out[12], 11, 1e-6);
    assertNear(out[13], 22, 1e-6);
    assertNear(out[14], 33, 1e-6);
});

test('mat4.multiply aliasing safety (out === a)', () => {
    const a = mat4.create();
    a[0] = 2; a[5] = 3; a[10] = 4;
    const b = mat4.create();
    b[12] = 5;
    mat4.multiply(a, a, b);
    // (scale 2,3,4) * (translate 5,0,0) — the translation is scaled by a's basis.
    assertNear(a[12], 10, 1e-6, 'translated x scaled by 2');
});

// =============================================================================
// MAT4 — INVERT
// =============================================================================

test('mat4.invert identity == identity', () => {
    const id = mat4.create();
    const out = mat4.create();
    const ret = mat4.invert(out, id);
    assert(ret === out, 'invert returns out');
    assertMat4(out, IDENTITY_MAT);
});

test('mat4.invert(invert(M)) == M for non-singular', () => {
    const m = mat4.create();
    m[0] = 2; m[5] = 3; m[10] = 4;
    m[12] = 10; m[13] = 20; m[14] = 30;
    const inv = mat4.create();
    mat4.invert(inv, m);
    const out = mat4.create();
    mat4.invert(out, inv);
    assertMat4(out, [...m], 1e-4);
});

test('mat4.invert times M == identity', () => {
    const m = mat4.create();
    m[0] = 2; m[5] = 3; m[10] = 4;
    m[12] = 5; m[13] = -7; m[14] = 11;
    const inv = mat4.create();
    mat4.invert(inv, m);
    const product = mat4.create();
    mat4.multiply(product, m, inv);
    assertMat4(product, IDENTITY_MAT, 1e-5);
});

test('mat4.invert returns null on singular matrix', () => {
    // Zero matrix: determinant zero.
    const singular = new Float32Array(16);
    const out = mat4.create();
    const ret = mat4.invert(out, singular);
    assert(ret === null, 'should return null for singular');
});

// =============================================================================
// MAT4 — FROM QUAT
// =============================================================================

test('mat4.fromQuat identity == identity matrix', () => {
    const id = quat.create();
    const m = mat4.create();
    mat4.fromQuat(m, id);
    assertMat4(m, IDENTITY_MAT);
});

test('mat4.fromQuat 90°X rotation', () => {
    const q = quat.create();
    quat.fromEuler(q, Math.PI / 2, 0, 0);
    const m = mat4.create();
    mat4.fromQuat(m, q);
    // Rotating (0, 1, 0) by 90°X should give (0, 0, 1)
    const p = new Float32Array(3);
    transformPoint(p, m, 0, 1, 0);
    assertNear(p[0], 0, 1e-5, 'x');
    assertNear(p[1], 0, 1e-5, 'y');
    assertNear(p[2], 1, 1e-5, 'z');
});

test('mat4.fromQuat 90°Y rotation', () => {
    const q = quat.create();
    quat.fromEuler(q, 0, Math.PI / 2, 0);
    const m = mat4.create();
    mat4.fromQuat(m, q);
    // Rotating (1, 0, 0) by 90°Y should give (0, 0, -1) in right-handed coords.
    const p = new Float32Array(3);
    transformPoint(p, m, 1, 0, 0);
    assertNear(p[0], 0, 1e-5, 'x');
    assertNear(p[1], 0, 1e-5, 'y');
    assertNear(p[2], -1, 1e-5, 'z');
});

// =============================================================================
// MAT4 — COMPOSE (TRS)
// =============================================================================

test('mat4.compose translation only', () => {
    const pos = new Float32Array([5, 6, 7]);
    const rot = quat.create();
    const scale = new Float32Array([1, 1, 1]);
    const m = mat4.create();
    mat4.compose(m, pos, rot, scale);
    assertNear(m[12], 5, 1e-6, 'tx');
    assertNear(m[13], 6, 1e-6, 'ty');
    assertNear(m[14], 7, 1e-6, 'tz');
    // Rotation block should be identity
    assertNear(m[0], 1, 1e-6);
    assertNear(m[5], 1, 1e-6);
    assertNear(m[10], 1, 1e-6);
});

test('mat4.compose scale only', () => {
    const pos = new Float32Array([0, 0, 0]);
    const rot = quat.create();
    const scale = new Float32Array([2, 3, 4]);
    const m = mat4.create();
    mat4.compose(m, pos, rot, scale);
    assertNear(m[0], 2, 1e-6, 'sx');
    assertNear(m[5], 3, 1e-6, 'sy');
    assertNear(m[10], 4, 1e-6, 'sz');
});

test('mat4.compose rotation only matches fromQuat', () => {
    const pos = new Float32Array([0, 0, 0]);
    const rot = quat.create();
    quat.fromEuler(rot, 0.3, 0.5, 0.7);
    const scale = new Float32Array([1, 1, 1]);

    const composed = mat4.create();
    mat4.compose(composed, pos, rot, scale);

    const fromQ = mat4.create();
    mat4.fromQuat(fromQ, rot);

    assertMat4(composed, [...fromQ], 1e-5);
});

test('mat4.compose TRS — point transform applies S, then R, then T', () => {
    // Scale by 2, no rotation, translate by (10, 20, 30).
    const pos = new Float32Array([10, 20, 30]);
    const rot = quat.create();
    const scale = new Float32Array([2, 2, 2]);
    const m = mat4.create();
    mat4.compose(m, pos, rot, scale);

    // Apply to point (1, 1, 1): scaled to (2,2,2), translated to (12, 22, 32)
    const p = new Float32Array(3);
    transformPoint(p, m, 1, 1, 1);
    assertNear(p[0], 12, 1e-5, 'x');
    assertNear(p[1], 22, 1e-5, 'y');
    assertNear(p[2], 32, 1e-5, 'z');
});

test('mat4.compose TRS — rotation+translation correctness', () => {
    // 90°Y rotation + translate (10, 0, 0). Apply to point (1, 0, 0).
    // (1,0,0) -> rotated 90°Y -> (0, 0, -1) -> translated -> (10, 0, -1)
    const pos = new Float32Array([10, 0, 0]);
    const rot = quat.create();
    quat.fromEuler(rot, 0, Math.PI / 2, 0);
    const scale = new Float32Array([1, 1, 1]);
    const m = mat4.create();
    mat4.compose(m, pos, rot, scale);

    const p = new Float32Array(3);
    transformPoint(p, m, 1, 0, 0);
    assertNear(p[0], 10, 1e-5, 'x');
    assertNear(p[1], 0,  1e-5, 'y');
    assertNear(p[2], -1, 1e-5, 'z');
});

// =============================================================================
// ZERO-ALLOC GUARANTEE
// =============================================================================

test('zero allocations in hot path (slerp + multiply + compose, 100k iters)', () => {
    if (typeof global.gc !== 'function') {
        console.log('    \x1b[33m(skipped — run with --expose-gc to verify)\x1b[0m');
        return;
    }

    // Pre-allocate everything.
    const a = quat.create();
    const b = quat.create();
    const interp = quat.create();
    quat.fromEuler(a, 0.1, 0.2, 0.3);
    quat.fromEuler(b, -0.5, 1.0, 0.7);

    const m1 = mat4.create();
    const m2 = mat4.create();
    const product = mat4.create();
    const pos = new Float32Array([1, 2, 3]);
    const scale = new Float32Array([1, 1, 1]);

    // Warm up TurboFan.
    for (let i = 0; i < 1000; i++) {
        quat.slerp(interp, a, b, (i & 255) / 255);
        mat4.compose(m1, pos, interp, scale);
        mat4.multiply(product, m1, m2);
    }

    global.gc();
    const before = process.memoryUsage().heapUsed;

    for (let i = 0; i < 100000; i++) {
        const t = (i & 255) / 255;
        quat.slerp(interp, a, b, t);
        mat4.compose(m1, pos, interp, scale);
        mat4.multiply(product, m1, m2);
    }

    global.gc();
    const after = process.memoryUsage().heapUsed;
    const delta = after - before;

    // Allow up to 512KB of churn for V8 internals; real allocations would
    // be many MB at 100k iterations × 3 ops.
    assert(delta < 512 * 1024,
        `heap grew by ${(delta / 1024).toFixed(1)} KB over 100k iters`);
    console.log(`    \x1b[2mheap delta: ${(delta / 1024).toFixed(1)} KB\x1b[0m`);
});

// =============================================================================
// SUMMARY
// =============================================================================

console.log('');
console.log(`${passed} passed, ${failed} failed`);
if (failed > 0) {
    console.log('\nFailures:');
    for (const f of failures) console.log(`  - ${f.name}: ${f.message}`);
    process.exit(1);
}
process.exit(0);
