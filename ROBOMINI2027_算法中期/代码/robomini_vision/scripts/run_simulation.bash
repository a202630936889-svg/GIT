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
sim_args=("side:=$side")
if [ "${ROBOMINI_HEADLESS:-0}" = 1 ]; then sim_args=(--headless "${sim_args[@]}"); fi
# Bash background jobs inherit ignored SIGINT. Reset it for ROS launch.
setsid env --default-signal=INT bash "$sim/local/run.bash" "${sim_args[@]}" &
sim_pid=$!
cleanup() {
  if kill -0 "$sim_pid" 2>/dev/null; then
    # run.bash execs flock, whose direct child is ROS launch. Let launch
    # signal its nodes once. A group-wide INT would reach them twice.
    local launcher
    launcher=$(pgrep -P "$sim_pid" -g "$sim_pid" -f 'ros2 launch robomini_sim sim.launch.py' | head -n1 || true)
    if [ -n "$launcher" ]; then
      kill -INT "$launcher" 2>/dev/null || true
      for ((i=0;i<150;i++)); do
        kill -0 "$sim_pid" 2>/dev/null || break
        sleep .1
      done
    fi
    if kill -0 "$sim_pid" 2>/dev/null; then
      echo 'ROS launch not ready or shutdown timed out; stopping owned session.' >&2
      kill -TERM -- "-$sim_pid" 2>/dev/null || true
    fi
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
