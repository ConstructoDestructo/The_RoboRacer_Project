# Loaded by ~/.bashrc in Codespaces (added by .devcontainer/post-create.sh).
# Adds the commands "sim" and "menu", and shows the menu in each new terminal.

ROBORACER_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

menu() {
    cat <<'MENU'

  ROBORACER CODESPACE: type a command and press Enter

    sim        Start the simulator. Wait for the link, then click it
               to watch in Foxglove (Ctrl+click, or Cmd+click on a Mac)
    Ctrl+C     Stop the simulator. Press it in the simulator's terminal
    codex      Start Codex, OpenAI's coding assistant
    claude     Start Claude Code, Anthropic's coding assistant
    menu       Show this list again

  Leave the simulator running and use a second terminal (the + button)
  for anything else.

MENU
}

sim() {
    if [ ! -f "$HOME/sim_ws/install/local_setup.bash" ]; then
        echo "The simulator is not ready yet. If this Codespace is new, it is still"
        echo "setting up. Wait for \"Codespace setup complete\", then type sim again."
        return 1
    fi
    if pgrep -f gym_bridge_launch.py >/dev/null 2>&1; then
        echo "The simulator is already running in another terminal."
        echo "Use the link there, or press Ctrl+C there to stop it."
        return 1
    fi
    "${ROBORACER_REPO}/launch_sim.sh"
}

# Only show the menu to a person, not to scripts or coding assistants
case $- in
    *i*) if [ -t 1 ]; then menu; fi ;;
esac
