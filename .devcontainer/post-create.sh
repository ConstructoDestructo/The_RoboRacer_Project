#!/usr/bin/env bash

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRIPT_SOURCE="$REPO_ROOT/FoxGlove_Simulator_SetUp"
SCRIPT_DESTINATION="$HOME/sim_ws_setup"

echo "Preparing F1TENTH Codespace..."

mkdir -p "$SCRIPT_DESTINATION"
cp "$SCRIPT_SOURCE/setup_sim_ws.sh" \
   "$SCRIPT_SOURCE/setup_sim_env.sh" \
   "$SCRIPT_DESTINATION/"

chmod +x "$SCRIPT_DESTINATION/setup_sim_ws.sh"
chmod +x "$SCRIPT_DESTINATION/setup_sim_env.sh"

# Older versions of this setup added the environment script to .bashrc.
# Remove that block so opening a terminal does not try to source the workspace
# before the first build has completed. launch_sim.sh sources it when needed.
if [ -f "$HOME/.bashrc" ]; then
    sed -i \
        '/^# Automatically prepare the F1TENTH simulator environment\.$/,/^fi$/d' \
        "$HOME/.bashrc"
fi

# Show the command menu in new terminals and add the "sim" command.
MENU_LINE="[ -f \"$REPO_ROOT/scripts/codespace_menu.sh\" ] && . \"$REPO_ROOT/scripts/codespace_menu.sh\""
touch "$HOME/.bashrc"
grep -qxF "$MENU_LINE" "$HOME/.bashrc" || printf '\n# RoboRacer command menu\n%s\n' "$MENU_LINE" >> "$HOME/.bashrc"

# Install Codex. Claude Code is installed by the feature in devcontainer.json.
# A failure here must not stop the simulator setup.
if npm install -g @openai/codex; then
    echo "Codex installed."
else
    echo "Codex did not install. The simulator setup will continue." >&2
    echo "Try again later with: npm install -g @openai/codex" >&2
fi

bash "$REPO_ROOT/scripts/link_custom_packages.sh"

if [ -f "$HOME/sim_ws/.prebuilt" ]; then
    # The simulator is already built into the image. Build only team packages.
    bash "$REPO_ROOT/scripts/build_custom_packages.sh"
else
    "$SCRIPT_DESTINATION/setup_sim_ws.sh"
fi

# Use the team's map and settings instead of the simulator's own.
if ! bash "$REPO_ROOT/scripts/apply_sim_config.sh"; then
    echo "Could not apply simulation/config/sim.yaml. The simulator will use its own settings." >&2
fi

echo
echo "Codespace setup complete."
echo "Open a new terminal to see the command menu, or type sim to start the simulator there."
