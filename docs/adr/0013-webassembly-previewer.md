# 13. WebAssembly previewer

- Status: Accepted
- Date: 2026-12-05

## Context

Phase 5 adds a way to look at a converted clip without installing
anything: a web page that converts a `.npy` or `.npz` file and plays the
result. The core crate is pure Rust (ADR 0003), so it can run in the
browser as WebAssembly. Choices to make: how to build and bind the module,
which 3D library to use, how to keep the page simple to host, and how to
test it in CI.

## Decision

- **Crate.** `crates/motion-bridge-wasm` wraps the core with wasm-bindgen.
  Like the Python bindings (ADR 0012), it is a separate Cargo workspace with
  its own lockfile, excluded from the root workspace. Its `convert`
  function takes the file's bytes and string options (`"smpl"` or
  `"joints"`, `"glb"` or `"bvh"`, up axis, layout, joint names, frame rate)
  and returns the output bytes with the frame count, frame rate, joint
  names and, for joint positions, the largest position error. The
  conversion is a plain Rust function, tested natively; the wasm-bindgen
  layer only converts types and errors.
- **Build.** `cargo build --target wasm32-unknown-unknown` and the
  `wasm-bindgen` CLI (`scripts/build_web.sh`), rather than wasm-pack. The
  crate pins wasm-bindgen exactly, and CI installs the CLI version read
  from `Cargo.lock`, because the two must match. The release build is
  optimized for size; the module is about 470 KB.
- **Page.** `web/` is a static page: one HTML file, one module script and a
  demo-data module, with no bundler and no npm dependencies. three.js
  0.187.0 comes from the jsDelivr CDN through an import map, pinned to one
  release. The page reads the file locally, converts it in the browser,
  loads the GLB with `GLTFLoader`, draws the skeleton with
  `SkeletonHelper` and plays the animation. It offers GLB and BVH downloads
  and a generated walk for trying it without data.
- **Tests.** Native Rust tests cover the conversion. In CI, a Node script
  loads the built module, converts the demo walk, checks the results and
  error messages, and writes GLB files that the Khronos glTF Validator then
  checks.
- **Hosting.** A Pages workflow builds and deploys `web/`, but runs only
  when started by hand; enabling GitHub Pages is a maintainer decision.

## Alternatives considered

- **wasm-pack.** Bundles the same steps, but adds another tool whose
  version must also match wasm-bindgen; the two commands are simple
  enough to run directly.
- **Rendering in Rust** (for example with wgpu). One language end to end,
  but far more code and a larger module than a glTF viewer in three.js.
- **A bundler and npm dependencies for the page.** Lockfiles and
  reproducible builds, but a build step and toolchain for a page of a few
  hundred lines. The import map keeps the page static.
- **Uploading files to a server.** Not needed: the conversion runs in the
  browser, so motion data never leaves the user's machine.

## Consequences

- The previewer works from any static file host, or from a local web
  server after `scripts/build_web.sh`; opening `index.html` from the file
  system does not work, because browsers block module scripts there.
- The page needs network access to the CDN for three.js.
- Updating three.js means changing both URLs in the import map and
  checking that `GLTFLoader` still plays the clips.
