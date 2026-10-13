# Talos VTOL — Webots forest simulation

A Webots (R2025a) simulation of the **Talos** tiltrotor UAV flying in a mixed forest.
The drone is generated from the original SolidWorks assembly (`talos/`), scaled to a ~2 m wingspan.

```
talos/                    SolidWorks sources (SLDPRT/SLDASM), STEP + STL exports, renders
tools/build_talos.py      STEP assembly -> Webots meshes + protos/Talos.proto
vtol_forest/              the Webots project (open worlds/forest.wbt)
  worlds/forest.wbt       forest world: grass floor, 4 mixed-tree blocks, 40x40 m clearing, Talos at origin
  protos/Talos.proto      GENERATED robot (2 tilting nacelles, 2 counter-rotating props, sensors, camera)
  protos/meshes/*.obj     GENERATED meshes (metres, Webots frame)
  worlds/arena.wbt        RoboGames Patchline-2 arena (x3) in the clearing, Talos flown by ArduPilot SITL
  protos/TalosForest.proto, TalosArena.proto   GENERATED (tools/build_forest.py, tools/build_arena.py)
  controllers/talos_hover     cascaded-PID hover controller + keyboard teleop (talos_params.py is GENERATED)
  controllers/talos_ardupilot ArduPilot SITL bridge (webots-python protocol, BiCopter outputs)
  controllers/talos_test      open-loop thrust smoke test
docker/                   ArduPilot SITL container (compose file, talos.parm, supervisord.conf)
scripts/fly_mission.py    pymavlink mission: take off, land on arena pads, return
docs/                     design notes
HANDOVER.md               current status, open issues, next steps  <- read this first
```

## Quick start

1. Install Webots **R2025a** (a native `.deb`/tarball install is recommended; the snap has file-access
   and GPU quirks — see HANDOVER.md).
2. Open `vtol_forest/worlds/forest.wbt`. First load downloads tree/sky PROTOs from GitHub (needs internet).
3. Keep the project somewhere ordinary (e.g. `~/talos-vtol`), not on an external/`/media` volume.

## Flying

- **Forest + built-in controller:** open `vtol_forest/worlds/forest.wbt`, press Play. The Talos takes off to 3 m.
  Click the 3D view, then arrows = move, Page Up/Down = climb/descend, A/D = yaw, L = land, T = take off, H = home.
  `controllerArgs ["demo"]` flies a waypoint square; `["goto", "X", "Y", "Z"]` flies to a point.
- **Arena + ArduPilot:** `./start.sh` (SITL in Docker), open `vtol_forest/worlds/arena.wbt`, press Play, then
  `.venv/bin/python scripts/fly_mission.py --pads 2 3`. MAVProxy map: http://localhost:6080/vnc.html,
  QGroundControl: udp 14550. `./stop.sh` to stop.

## Regenerating the drone

```bash
python3 -m venv .venv && .venv/bin/pip install cadquery trimesh numpy
.venv/bin/python tools/build_talos.py --span 2.0      # rewrites protos/Talos.proto, protos/meshes/, talos_params.py
```

`Talos.proto` and `meshes/` are generated — edit `tools/build_talos.py`, not the outputs.

## Robot interface (devices)

| Device | Name(s) | Notes |
|---|---|---|
| Rotor motors | `motor_left`, `motor_right` | velocity control (`setPosition(inf)`), rad/s; thrust needs left -w, right +w |
| Nacelle tilt | `tilt_left`, `tilt_right` (+`_sensor`) | position control, 0 = airplane, ~1.5708 = hover, range -0.1..2.0 |
| Sensors | `imu`, `gyro`, `accelerometer`, `gps`, `compass` | |
| Camera | `camera` | 640x360 nose camera |

Body frame: +x nose, +y left, +z up, origin at the hover centre of mass. ~7.3 kg total.
