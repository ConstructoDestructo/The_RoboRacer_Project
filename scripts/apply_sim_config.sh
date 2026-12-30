#!/usr/bin/env bash
# Makes the simulator use the team's settings and maps from simulation/.

set -e

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE="$HOME/sim_ws"
SIMULATOR="$WORKSPACE/src/f1tenth_gym_ros"

cp "$REPO_ROOT/simulation/config/sim.yaml" "$SIMULATOR/config/sim.yaml"
if [ -d "$REPO_ROOT/simulation/maps" ]; then
    cp -a "$REPO_ROOT/simulation/maps/." "$SIMULATOR/maps/"
fi

source "$WORKSPACE/.venv/bin/activate"
source /opt/ros/humble/setup.bash
cd "$WORKSPACE"
colcon build --symlink-install --packages-select f1tenth_gym_ros

echo "Simulator settings applied: $(grep -m1 'map_path:' "$SIMULATOR/config/sim.yaml" | xargs)"
