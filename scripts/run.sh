#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root/gemx"
mkdir -p "$project_root/outputs/gemx"
.venv/bin/python -u sonic_simulation.py > "$project_root/outputs/gemx/sonic-simulation.log" 2>&1 &
simulation_pid=$!
cleanup() {
  kill "$simulation_pid" 2>/dev/null || true
  wait "$simulation_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
.venv/bin/python -u realtime_server.py
