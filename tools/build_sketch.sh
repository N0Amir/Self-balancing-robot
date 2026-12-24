#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKETCH_DIR="$REPO_ROOT/firmware/self_balancing_robot"
OUT_DIR="$REPO_ROOT/build"
FQBN="${FQBN:-arduino:avr:nano}"

if ! command -v arduino-cli >/dev/null 2>&1; then
    echo "Error: arduino-cli is not installed or not in PATH." >&2
    exit 1
fi

if [ ! -d "$SKETCH_DIR" ]; then
    echo "Error: sketch folder not found: $SKETCH_DIR" >&2
    exit 1
fi

mkdir -p "$OUT_DIR"
arduino-cli compile --fqbn "$FQBN" --output-dir "$OUT_DIR" "$SKETCH_DIR"
