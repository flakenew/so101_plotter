#!/usr/bin/env bash
set -euo pipefail

export LIBGL_ALWAYS_SOFTWARE=1
children=()

cleanup() {
    kill "${children[@]}" 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

Xvfb "$DISPLAY" -screen 0 1440x900x24 -ac -nolisten tcp &
children+=("$!")
for ((attempt = 0; attempt < 100; attempt++)); do
    xwininfo -root >/dev/null 2>&1 && break
    kill -0 "${children[0]}" 2>/dev/null || break
    sleep 0.1
done
if ! xwininfo -root >/dev/null 2>&1; then
    echo "X server did not start on $DISPLAY" >&2
    exit 1
fi

openbox &
children+=("$!")
x11vnc -display "$DISPLAY" -forever -shared -nopw -localhost -rfbport 5900 &
children+=("$!")
websockify --web=/usr/share/novnc 6080 127.0.0.1:5900 &
children+=("$!")
"$@" &
children+=("$!")
wait -n "${children[@]}"
