// The previewer: converts a motion file with the motion-bridge WebAssembly
// module and plays the resulting GLB with three.js.

import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import init, { convert, version } from './pkg/motion_bridge_wasm.js';
import { walkNpy } from './demo.js';

const $ = (id) => document.getElementById(id);
const status = $('status');

// Scene: a grid floor, light, and an orbiting camera.
const viewport = $('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
viewport.append(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x20242a);
scene.add(new THREE.GridHelper(10, 20, 0x888888, 0x444444));
scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 2));
const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
camera.position.set(2.5, 1.6, 3.5);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0.9, 0);
controls.update();

function resize() {
  const { clientWidth: width, clientHeight: height } = viewport;
  renderer.setSize(width, height);
  camera.aspect = width / Math.max(height, 1);
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

const clock = new THREE.Clock();
let mixer = null;
let model = null;
let playing = true;
renderer.setAnimationLoop(() => {
  const delta = clock.getDelta();
  if (mixer && playing) {
    mixer.update(delta);
  }
  renderer.render(scene, camera);
});

// The last input, kept so that changing an option converts it again.
let input = null;

function options(output) {
  const fps = Number.parseFloat($('fps').value);
  return [
    $('input').value,
    output,
    $('up').value,
    $('layout').value,
    $('names').value,
    Number.isFinite(fps) && fps > 0 ? fps : undefined,
  ];
}

function show(message, isError = false) {
  status.textContent = message;
  status.classList.toggle('error', isError);
}

function download(bytes, extension, type) {
  const url = URL.createObjectURL(new Blob([bytes], { type }));
  const link = document.createElement('a');
  link.href = url;
  link.download = `${input.name}.${extension}`;
  link.click();
  URL.revokeObjectURL(url);
}

function preview(glb) {
  new GLTFLoader().parse(glb.buffer, '', (gltf) => {
    if (model) {
      scene.remove(model.root, model.helper);
    }
    const helper = new THREE.SkeletonHelper(gltf.scene);
    helper.material.linewidth = 2;
    scene.add(gltf.scene, helper);
    model = { root: gltf.scene, helper };
    mixer = new THREE.AnimationMixer(gltf.scene);
    if (gltf.animations.length > 0) {
      mixer.clipAction(gltf.animations[0]).play();
    }
  }, (error) => show(`Could not display the GLB: ${error.message ?? error}`, true));
}

/** Converts the input and returns the output bytes, freeing the result. */
function convertBytes(output) {
  const result = convert(input.bytes, ...options(output));
  try {
    return result.bytes;
  } finally {
    result.free();
  }
}

function run() {
  if (!input) {
    return;
  }
  let result = null;
  try {
    result = convert(input.bytes, ...options('glb'));
    preview(result.bytes);
    const lines = [
      `${input.name}: ${result.frames} frames at ${result.fps} fps, ${result.joints} joints`,
    ];
    if (!result.fileHasFps && options('glb')[5] === undefined) {
      lines.push('No frame rate in the file; assumed 20 fps.');
    }
    if (result.maxPositionError !== undefined) {
      lines.push(`Largest position error: ${(result.maxPositionError * 1000).toFixed(1)} mm`);
    }
    show(lines.join('\n'));
    for (const id of ['play', 'glb', 'bvh']) {
      $(id).disabled = false;
    }
  } catch (error) {
    show(error.message ?? String(error), true);
  } finally {
    result?.free();
  }
}

async function main() {
  await init();
  $('version').textContent = `motion-bridge ${version()}, three.js r${THREE.REVISION}`;
  show('Choose a motion file, or try the generated walk.');

  $('file').addEventListener('change', async (event) => {
    const [file] = event.target.files;
    if (file) {
      input = {
        name: file.name.replace(/\.(npy|npz)$/i, ''),
        bytes: new Uint8Array(await file.arrayBuffer()),
      };
      run();
    }
  });
  $('demo').addEventListener('click', () => {
    $('input').value = 'smpl';
    $('fps').value = '30';
    input = { name: 'walk', bytes: walkNpy() };
    run();
  });
  for (const id of ['input', 'up', 'layout', 'names', 'fps']) {
    $(id).addEventListener('change', run);
  }
  $('play').addEventListener('click', () => {
    playing = !playing;
    $('play').textContent = playing ? 'Pause' : 'Play';
  });
  $('glb').addEventListener('click', () => {
    download(convertBytes('glb'), 'glb', 'model/gltf-binary');
  });
  $('bvh').addEventListener('click', () => {
    download(convertBytes('bvh'), 'bvh', 'text/plain');
  });
}

main().catch((error) => show(`Could not start: ${error.message ?? error}`, true));
