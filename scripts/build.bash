#!/bin/bash
set -eo pipefail
source "${ROBOMINI_SIM_DIR:-$HOME/Projects/robomini_sim}/local/env.bash"
cd "${ROBOMINI_SIM_DIR:-$HOME/Projects/robomini_sim}/ros2_ws"
colcon build --symlink-install --packages-select robomini_vision
