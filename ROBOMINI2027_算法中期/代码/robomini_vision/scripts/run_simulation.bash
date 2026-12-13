#!/bin/bash
# Uses the locally prepared official simulator; owns and stops only its child.
set -eo pipefail
mode="${1:-observe}"
side="${2:-blue}"
case "$mode" in observe|auto|assess) ;; *) echo 'Mode must be observe, auto or assess'; exit 2;; esac
case "$side" in blue|red) ;; *) echo 'Side must be blue or red'; exit 2;; esac
project="$(cd "$(dirname "$0")/.." && pwd)"
sim="${ROBOMINI_SIM_DIR:-$HOME/Projects/robomini_sim}"
source "$sim/local/env.bash"
config="$project/config/simulation.yaml"
if [ "$side" = red ]; then config="$project/config/simulation_red.yaml"; fi
if ! flock -n /tmp/robomini-sim-hsr.lock true; then
  echo 'A simulator is already running. Close its terminal/window before using this all-in-one launcher.'
  exit 2
fi
setsid bash "$sim/local/run.bash" "side:=$side" &
sim_pid=$!
cleanup() {
  if kill -0 "$sim_pid" 2>/dev/null; then
    kill -INT -- "-$sim_pid" 2>/dev/null || true
    wait "$sim_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if [ "$mode" = assess ]; then
  output="${3:-$project/recordings/$(date +%Y%m%d-%H%M%S)-$side}"
  python3 -m robomini_vision.assessment --output "$output" --side "$side" --geometry-config "$config"
else
  auto=false
  if [ "$mode" = auto ]; then auto=true; fi
  ros2 run robomini_vision vision_node --ros-args -p use_sim_time:=true \
    -p display:=true -p "auto_fire:=$auto" -p "geometry_config:=$config"
fi
