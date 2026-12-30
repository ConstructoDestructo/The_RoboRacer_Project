#!/usr/bin/env bash
# Codespaces only: waits for the simulator, makes its Foxglove port public, and
# opens Foxglove in your browser, already connected. Also prints the link.
# launch_sim.sh runs this in the background. Usage:
#   foxglove_link.sh [sim_pid]   wait for the simulator, then open Foxglove
#   foxglove_link.sh --now       open it for a simulator that is already running
# To only print the link, set FOXGLOVE_AUTO_OPEN=no.

# To open the team layout automatically, save it in Foxglove and put its ID here.
# The ID is in the page address (layoutId=...) when the layout is open.
LAYOUT_ID="${FOXGLOVE_LAYOUT_ID:-}"

PORT=8765
SIM_PID="${1:-}"
WAIT=120
if [ "${SIM_PID}" = "--now" ]; then SIM_PID=""; WAIT=0; fi
LAYOUT_FILE="https://raw.githubusercontent.com/f1tenth/f1tenth_gym_ros/dev-humble/config/foxglove/gym_bridge_foxglove.json"

[ "${CODESPACES:-}" = "true" ] && [ -n "${CODESPACE_NAME:-}" ] || exit 0

sim_running() { [ -z "${SIM_PID}" ] || kill -0 "${SIM_PID}" 2>/dev/null; }

# True once something is listening on PORT (state 0A = listening)
port_open() {
    cat /proc/net/tcp /proc/net/tcp6 2>/dev/null | awk -v port="$(printf ':%04X' "${PORT}")" \
        '$4 == "0A" && substr($2, length($2) - 4) == port { found = 1 } END { exit !found }'
}

port_is_public() {
    [ "$(gh codespace ports -c "${CODESPACE_NAME}" --json sourcePort,visibility \
        --jq ".[] | select(.sourcePort == ${PORT}) | .visibility" 2>/dev/null)" = "public" ]
}

for _ in $(seq "${WAIT}"); do
    sim_running || exit 0
    port_open && break
    sleep 1
done
if ! port_open; then
    if [ "${WAIT}" = 0 ]; then
        echo "The simulator is not running. Type sim to start it."
        exit 1
    fi
    echo "Foxglove did not start on port ${PORT}. Check the messages above." >&2
    exit 1
fi

# The port can take a moment to be forwarded, so set it, check it, and retry.
public=no
if command -v gh >/dev/null; then
    for _ in $(seq 10); do
        sim_running || exit 0
        gh codespace ports visibility "${PORT}:public" -c "${CODESPACE_NAME}" >/dev/null 2>&1
        if port_is_public; then public=yes; break; fi
        sleep 2
    done
fi
[ "${WAIT}" = 0 ] || sleep 2   # let the simulator's startup messages finish first
sim_running || exit 0

DOMAIN="${GITHUB_CODESPACES_PORT_FORWARDING_DOMAIN:-app.github.dev}"
LINK="https://app.foxglove.dev/~/view?ds=foxglove-websocket&ds.url=wss%3A%2F%2F${CODESPACE_NAME}-${PORT}.${DOMAIN}%2F"
[ -n "${LAYOUT_ID}" ] && LINK="${LINK}&layoutId=${LAYOUT_ID}"

# VS Code sets BROWSER in its terminals. It opens pages on your own computer.
auto_open=no
if [ "${public}" = "yes" ] && [ "${FOXGLOVE_AUTO_OPEN:-yes}" != "no" ] && [ -n "${BROWSER:-}" ]; then
    auto_open=yes
fi

echo
echo "=================================================================="
if [ "${auto_open}" = "yes" ]; then
    echo " SIMULATOR READY. Opening Foxglove in your browser."
    echo " If VS Code asks to open the website, choose Open."
    echo
    echo " Nothing opened? Hold Ctrl (Cmd on Mac) and click this link:"
else
    echo " SIMULATOR READY. Hold Ctrl (Cmd on Mac) and click this link:"
fi
echo
echo " ${LINK}"
if [ "${public}" = "no" ]; then
    echo
    echo " Could not make the port public automatically. Do this first:"
    echo " open the PORTS tab, right-click ${PORT}, then Port Visibility > Public."
fi
if [ -z "${LAYOUT_ID}" ]; then
    echo
    echo " First time only: save this file, then import it in Foxglove's"
    echo " Layouts menu: ${LAYOUT_FILE}"
fi
echo
if [ "${WAIT}" != 0 ]; then
    echo " Keep this terminal open. Press Ctrl+C here to stop the simulator."
fi
echo "=================================================================="
echo

# Last, because this can wait until the person answers VS Code's question.
if [ "${auto_open}" = "yes" ]; then
    "${BROWSER}" "${LINK}" >/dev/null 2>&1 || echo "Foxglove did not open by itself. Click the link above."
fi
