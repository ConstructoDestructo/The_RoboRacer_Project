#!/usr/bin/env bash
# Builds only the packages in custom_packages, using a simulator workspace that
# is already built. Used when a Codespace starts from the prebuilt image.

set -e

WORKSPACE="$HOME/sim_ws"

source "$WORKSPACE/.venv/bin/activate"
source /opt/ros/humble/setup.bash
cd "$WORKSPACE"

mapfile -t PACKAGES < <(colcon list --names-only --base-paths src/custom_packages)
if [ "${#PACKAGES[@]}" -eq 0 ]; then
    echo "No team packages to build."
    exit 0
fi

# Install anything a package needs that the image does not have yet.
ROSDEP_OPTIONS=(--from-paths src --ignore-src --rosdistro humble --skip-keys python3-scipy)
if ! rosdep check "${ROSDEP_OPTIONS[@]}" >/dev/null 2>&1; then
    echo "Installing new package dependencies..."
    apt-get update
    rosdep install "${ROSDEP_OPTIONS[@]}" -y
fi

echo "Building team packages: ${PACKAGES[*]}"
if ! colcon build --symlink-install --continue-on-error --packages-select "${PACKAGES[@]}"; then
    # The simulator still works, so one broken package should not stop setup.
    echo "Some team packages did not build. See the errors above." >&2
    echo "The simulator still works. Fix the package, then build it again." >&2
fi
