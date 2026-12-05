// Builds a small demo input in the browser or in Node: a procedural walk
// cycle as SMPL axis-angle parameters, saved as a NumPy .npy file.

/**
 * Returns the bytes of a little-endian float64 `.npy` file.
 * @param {number[]} shape
 * @param {Float64Array} data
 * @returns {Uint8Array}
 */
export function npyBytes(shape, data) {
  const dims = shape.length === 1 ? `(${shape[0]},)` : `(${shape.join(', ')})`;
  let header = `{'descr': '<f8', 'fortran_order': False, 'shape': ${dims}, }`;
  // The magic, version and length take 10 bytes; pad to a multiple of 64.
  while ((10 + header.length + 1) % 64 !== 0) {
    header += ' ';
  }
  header += '\n';
  const bytes = new Uint8Array(10 + header.length + data.length * 8);
  bytes.set([0x93, 0x4e, 0x55, 0x4d, 0x50, 0x59, 1, 0], 0); // \x93NUMPY v1.0
  new DataView(bytes.buffer).setUint16(8, header.length, true);
  for (let i = 0; i < header.length; i += 1) {
    bytes[10 + i] = header.charCodeAt(i);
  }
  const values = new DataView(bytes.buffer, 10 + header.length);
  data.forEach((value, i) => values.setFloat64(i * 8, value, true));
  return bytes;
}

/**
 * Returns two seconds of a walk cycle at 30 fps as a `.npy` file of
 * 22-joint SMPL poses, shape [frames, 66].
 * @returns {Uint8Array}
 */
export function walkNpy() {
  const frames = 60;
  const joints = 22;
  const poses = new Float64Array(frames * joints * 3);
  const set = (frame, joint, x, y, z) => {
    poses.set([x, y, z], (frame * joints + joint) * 3);
  };
  for (let frame = 0; frame < frames; frame += 1) {
    const phase = (2 * Math.PI * frame) / frames;
    const swing = 0.5 * Math.sin(phase);
    set(frame, 0, 0, 0.1 * Math.sin(phase), 0); // pelvis turns
    set(frame, 1, -swing, 0, 0); // left hip
    set(frame, 2, swing, 0, 0); // right hip
    set(frame, 4, 0.6 * (1 + Math.cos(phase)), 0, 0); // left knee
    set(frame, 5, 0.6 * (1 - Math.cos(phase)), 0, 0); // right knee
    set(frame, 16, swing, 0, -1.2); // left shoulder
    set(frame, 17, -swing, 0, 1.2); // right shoulder
    set(frame, 18, 0, -0.3, 0); // left elbow
    set(frame, 19, 0, 0.3, 0); // right elbow
  }
  return npyBytes([frames, joints * 3], poses);
}
