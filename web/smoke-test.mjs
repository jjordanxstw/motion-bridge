// Checks the built WebAssembly module in Node: converts the demo walk to
// GLB and BVH and writes the GLB files for the glTF Validator.
//
// Usage: node web/smoke-test.mjs <output directory>
// Build web/pkg first (see CONTRIBUTING.md).

import assert from 'node:assert/strict';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { initSync, convert, version } from './pkg/motion_bridge_wasm.js';
import { walkNpy } from './demo.js';

const output = process.argv[2];
if (!output) {
  console.error('usage: node web/smoke-test.mjs <output directory>');
  process.exit(2);
}
await mkdir(output, { recursive: true });

const wasm = await readFile(new URL('pkg/motion_bridge_wasm_bg.wasm', import.meta.url));
initSync({ module: wasm });
console.log(`motion-bridge ${version()}`);

const walk = walkNpy();

const glb = convert(walk, 'smpl', 'glb', 'y', '', '', 30);
assert.equal(glb.frames, 60);
assert.equal(glb.fps, 30);
assert.equal(glb.joints, 22);
assert.equal(glb.fileHasFps, false);
assert.equal(glb.maxPositionError, undefined);
const glbBytes = glb.bytes;
assert.equal(new TextDecoder().decode(glbBytes.subarray(0, 4)), 'glTF');
await writeFile(join(output, 'wasm-walk.glb'), glbBytes);
glb.free();

const mixamo = convert(walk, 'smpl', 'glb', 'y', '', 'mixamo', 30);
assert.deepEqual(mixamo.jointNames.slice(0, 2), ['Hips', 'LeftUpLeg']);
await writeFile(join(output, 'wasm-walk-mixamo.glb'), mixamo.bytes);
mixamo.free();

const bvh = convert(walk, 'smpl', 'bvh', 'y', 'body22', '', undefined);
const text = new TextDecoder().decode(bvh.bytes);
assert.ok(text.startsWith('HIERARCHY\nROOT pelvis\n'), text.slice(0, 40));
assert.ok(text.includes('Frame Time: 0.05\n'), 'the default frame rate is 20 fps');
bvh.free();

assert.throws(() => convert(new Uint8Array([1, 2, 3]), 'smpl', 'glb', 'y', '', '', undefined), {
  message: /not a NumPy file/,
});
assert.throws(() => convert(walk, 'smpl', 'fbx', 'y', '', '', undefined), {
  message: /invalid output "fbx"/,
});

console.log(`ok: wrote GLB files to ${output}`);
