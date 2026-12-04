// Checks glTF files with the Khronos glTF Validator and fails on any error
// or warning. Informational messages and hints are printed but allowed.
//
// Usage: node validate.mjs <file.glb>...

import { readFile } from 'node:fs/promises';
import { basename } from 'node:path';
import validator from 'gltf-validator';

const SEVERITIES = ['error', 'warning', 'info', 'hint'];

const files = process.argv.slice(2);
if (files.length === 0) {
  console.error('usage: node validate.mjs <file.glb>...');
  process.exit(2);
}

console.log(`glTF Validator ${validator.version()}`);
let failed = false;
for (const file of files) {
  const bytes = new Uint8Array(await readFile(file));
  const report = await validator.validateBytes(bytes, {
    uri: basename(file),
    maxIssues: 0, // report every issue
  });
  const { numErrors, numWarnings, numInfos, numHints, messages } = report.issues;
  console.log(
    `${file}: ${numErrors} errors, ${numWarnings} warnings, ${numInfos} infos, ${numHints} hints`,
  );
  for (const message of messages) {
    const where = message.pointer ? ` at ${message.pointer}` : '';
    console.log(`  ${SEVERITIES[message.severity]}: ${message.code}: ${message.message}${where}`);
  }
  if (numErrors > 0 || numWarnings > 0) {
    failed = true;
  }
}
process.exit(failed ? 1 : 0);
