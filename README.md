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
  controllers/talos_test  thrust/sign smoke test
  controllers/talos_hover (empty - hover controller still to be written)
docs/                     design notes
HANDOVER.md               current status, open issues, next steps  <- read this first
```

## Quick start

1. Install Webots **R2025a** (a native `.deb`/tarball install is recommended; the snap has file-access
   and GPU quirks — see HANDOVER.md).
2. Open `vtol_forest/worlds/forest.wbt`. First load downloads tree/sky PROTOs from GitHub (needs internet).
3. Keep the project somewhere ordinary (e.g. `~/talos-vtol`), not on an external/`/media` volume.

## Regenerating the drone

```bash
python3 -m venv .venv && .venv/bin/pip install cadquery trimesh numpy
.venv/bin/python tools/build_talos.py --span 2.0      # rewrites protos/Talos.proto and protos/meshes/
```

`Talos.proto` and `meshes/` are generated — edit `tools/build_talos.py`, not the outputs.

## Robot interface (devices)

| Device | Name(s) | Notes |
|---|---|---|
| Rotor motors | `motor_left`, `motor_right` | velocity control (`setPosition(inf)`), rad/s, counter-rotating |
| Nacelle tilt | `tilt_left`, `tilt_right` (+`_sensor`) | position control, 0 = airplane, ~1.5708 = hover, range -0.1..1.75 |
| Sensors | `imu`, `gyro`, `accelerometer`, `gps`, `compass` | |
| Camera | `camera` | 640x360 nose camera |

Body frame: +x nose, +y left, +z up, origin at the hover centre of mass. ~7.3 kg total.
