#!/bin/sh
# Builds the motion-bridge WebAssembly module into web/pkg for the previewer.
#
# Needs the wasm32-unknown-unknown Rust target and wasm-bindgen-cli at the
# version pinned in crates/motion-bridge-wasm/Cargo.toml.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
crate="$root/crates/motion-bridge-wasm"
cargo build --manifest-path "$crate/Cargo.toml" --target wasm32-unknown-unknown --release --locked
target_dir=${CARGO_TARGET_DIR:-$crate/target}
wasm-bindgen --target web --out-dir "$root/web/pkg" \
  "$target_dir/wasm32-unknown-unknown/release/motion_bridge_wasm.wasm"
echo "built $root/web/pkg"
