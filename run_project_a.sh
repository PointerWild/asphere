#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$ROOT/build"
if [[ $# -lt 1 ]]; then echo 'Usage: ./run_project_a.sh --build | --test | --validate-config | --show-config | --all --assume-mm-for-simulation [--config FILE]'; exit 2; fi
COMMAND="$1"; shift
case "$COMMAND" in
 --build) cmake -S "$ROOT" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON; cmake --build "$BUILD_DIR" --parallel 4;;
 --test) ctest --test-dir "$BUILD_DIR" --output-on-failure;;
 --all|--generate|--geometry|--verify|--validate-config|--show-config)
   if [[ ! -x "$BUILD_DIR/project_code_a" ]]; then echo 'Build first: ./run_project_a.sh --build' >&2; exit 2; fi
   cd "$ROOT"; exec "$BUILD_DIR/project_code_a" "$COMMAND" "$@";;
 *) echo "Unknown command: $COMMAND" >&2; exit 2;;
esac
