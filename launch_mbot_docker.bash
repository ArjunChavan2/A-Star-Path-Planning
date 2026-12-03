#!/usr/bin/env bash
# Start the pub/sub gateway (with the /mbot/* services) and the visualizer UI, ready to talk to
# an MBot Bridge. Usage: ./launch_mbot_docker.bash [ROBOT_HOST [BRIDGE_PORT]]
# ROBOT_HOST / BRIDGE_PORT only pre-fill the UI form (env MBOT_HOST / MBOT_PORT work too);
# the connection is made from the page. Ctrl-C stops everything.
set -euo pipefail
cd "$(dirname "$0")"

export MBOT_HOST="${1:-${MBOT_HOST:-}}"
export MBOT_PORT="${2:-${MBOT_PORT:-5005}}"

make build

if [[ -n "$MBOT_HOST" ]]; then
  python3 - "$MBOT_HOST" "$MBOT_PORT" <<'PY' 2>/dev/null || echo "warning: cannot reach $MBOT_HOST:$MBOT_PORT yet; the UI will report errors until the MBot Bridge is up" >&2
import socket, sys
socket.create_connection((sys.argv[1], int(sys.argv[2])), timeout=3).close()
PY
fi

make run &
gateway=$!
trap 'kill "$gateway" 2>/dev/null || true; wait "$gateway" 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM

for _ in $(seq 50); do
  python3 -c "import socket; socket.create_connection(('127.0.0.1', 9095), 0.2).close()" 2>/dev/null && break
  kill -0 "$gateway" 2>/dev/null || { echo "gateway failed to start (is port 9095 in use?)" >&2; exit 1; }
  sleep 0.2
done

echo "Gateway on 127.0.0.1:9095. Open http://127.0.0.1:8800 and use the MBot Bridge panel."
python3 tools/visualizer/server.py
