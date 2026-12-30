#!/usr/bin/env bash
# Runs inside the new image before it is published. Sets up a Codespace the
# normal way, then checks that the tools and the simulator work.

set -eo pipefail

fail() { echo "CHECK FAILED: $1" >&2; exit 1; }

[ -f "$HOME/sim_ws/.prebuilt" ] || fail "the simulator is not built into the image"

START=$SECONDS
bash .devcontainer/post-create.sh
echo "Codespace setup took $((SECONDS - START)) seconds."

codex --version || fail "codex"
claude --version || fail "claude"
gh --version || fail "gh"

source "$HOME/sim_ws_setup/setup_sim_env.sh"
[[ "$(ros2 pkg executables gap_follow)" == *reactive_node* ]] || fail "gap_follow did not build"
[[ -n "$(ros2 pkg executables auto_emer_braking)" ]] || fail "auto_emer_braking did not build"

INSTALLED="$(ros2 pkg prefix f1tenth_gym_ros)/share/f1tenth_gym_ros/config/sim.yaml"
cmp simulation/config/sim.yaml "$INSTALLED" || fail "the simulator is not using the team's sim.yaml"

./launch_sim.sh > /tmp/sim.log 2>&1 &
if ! timeout 90 bash -c 'until timeout 10 ros2 topic echo --once /scan >/dev/null 2>&1; do sleep 1; done'; then
    tail -50 /tmp/sim.log
    fail "the simulator did not publish /scan"
fi
echo "All checks passed."
