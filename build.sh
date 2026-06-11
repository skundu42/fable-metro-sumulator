#!/usr/bin/env bash
# Build the Rust simulation to WASM and stage it next to the web files.
set -euo pipefail
cd "$(dirname "$0")"

if ! rustup target list --installed | grep -q wasm32-unknown-unknown; then
  echo "Installing wasm32-unknown-unknown target..."
  rustup target add wasm32-unknown-unknown
fi

cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/metro_sim.wasm web/metro_sim.wasm
ls -la web/metro_sim.wasm
echo "Done. Serve with:  ./serve.sh   then open http://localhost:8000"
