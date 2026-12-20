#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
build_dir="$root_dir/build"
if [[ $# -gt 1 ]]; then
  echo "Usage: ./run.sh [new output directory]" >&2
  exit 2
fi
output_dir="${1:-$root_dir/output/run_$(date +%Y%m%d_%H%M%S_%N)}"
if [[ "$output_dir" != /* ]]; then
  output_dir="$PWD/$output_dir"
fi
if [[ -e "$output_dir" ]]; then
  echo "Output already exists: $output_dir" >&2
  exit 2
fi

# This program uses the distribution's PCL/USB libraries and does not need
# camera SDK or ROS loader paths inherited from an interactive shell.
env -u LD_LIBRARY_PATH cmake -S "$root_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
env -u LD_LIBRARY_PATH cmake --build "$build_dir" --parallel 2
env -u LD_LIBRARY_PATH ctest --test-dir "$build_dir" --output-on-failure
mkdir -p "$(dirname "$output_dir")"
env -u LD_LIBRARY_PATH "$build_dir/dynamic_demo" "$output_dir"
python3 "$root_dir/demo/render.py" "$output_dir"
printf '\nOpen in a modern browser: %s/index.html\n' "$output_dir"
