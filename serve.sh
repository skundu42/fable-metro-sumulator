#!/usr/bin/env bash
# WASM + ES modules need an HTTP server (file:// won't work).
cd "$(dirname "$0")/web"
exec python3 -m http.server "${1:-8000}"
