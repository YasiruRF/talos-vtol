#!/usr/bin/env bash
# Start ArduPilot SITL (Docker) for the Talos arena. Then open vtol_forest/worlds/arena.wbt in Webots.
set -e
cd "$(dirname "$0")/docker"
docker compose up -d
echo
echo "ArduPilot SITL starting (first start compiles ArduCopter: a few minutes)."
echo "  logs:     docker logs -f talos-sitl   (or: docker exec talos-sitl tail -f /var/log/supervisor/ardupilot-sitl.log)"
echo "  MAVProxy: http://localhost:6080/vnc.html?autoconnect=true"
echo "  MAVLink:  tcp:127.0.0.1:5760   udp:127.0.0.1:14550 (QGroundControl)"
echo "Next: webots vtol_forest/worlds/arena.wbt  (press Play), then: .venv/bin/python scripts/fly_mission.py"
(command -v xdg-open >/dev/null && xdg-open "http://localhost:6080/vnc.html?autoconnect=true" >/dev/null 2>&1 &) || true
