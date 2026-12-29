#!/usr/bin/env bash

set -e

source "$HOME/sim_ws_setup/setup_sim_env.sh"

# In a Codespace, print a ready-to-click Foxglove link once the simulator is up.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "${REPO_ROOT}/scripts/foxglove_link.sh" "$$" &

exec ros2 launch f1tenth_gym_ros gym_bridge_launch.py open_foxglove:=false
