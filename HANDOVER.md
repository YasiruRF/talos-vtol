# Handover (updated 2026-10-13)

Goal: Webots forest world + the Talos tiltrotor from the SolidWorks files, flyable in hover (nacelle tilt,
simple thrust model), now also flown by ArduPilot SITL in a RoboGames-style landing arena.

## Decisions made (don't re-ask)
- Drone = **Talos tiltrotor** (`talos/`), **2 m span**, mass **estimated 7.3 kg** (user: "estimate for me").
- Hover + tilt flight model with Webots `Propeller`; forward-flight left open.
- Forest: mixed trees, medium density, flat ground, 40 x 40 m clearing at the origin.
- Props/nacelles are separate moving parts; props render as the **real spinning blades** (user rejected the blur disc).
- Arena = RoboGames Patchline-2 layout (github.com/YasiruRF/robogames-patchline-2) **scaled x3** for the Talos,
  placed in the forest clearing. ArduPilot = **ArduCopter BiCopter frame** (FRAME_CLASS 10) in Docker.

## Status
| Item | State |
|---|---|
| Forest world `worlds/forest.wbt` + `talos_hover` controller | **works** (headless demo: takeoff, 6 m square with yaw turns, lands 5 cm from start) |
| Tree collision (`tools/build_forest.py`) | **works** (drone stops against a canopy, stays level) |
| Nose camera | **works** (was black: never enabled + sat inside the nose) |
| Drone visuals (`tools/build_talos.py`) | per-face materials matching the SolidWorks renders, CAD inertias, trimesh collision |
| Arena world `worlds/arena.wbt` + `talos_ardupilot` bridge | loads; bridge verified against a stand-in SITL (packets, NED frame, thrust) |
| ArduPilot SITL in Docker (`docker/`, `start.sh`) | written, **NOT run yet** - image download was interrupted (slow internet) |

## Bugs fixed this session (why the drone "didn't lift" / "spun weirdly")
1. Right rotor spun -w with a +k thrust constant: thrust = k w|w| -> it pushed **down**, cancelling the left one.
2. Webots runs Propeller motors kinematically and ramps speed at **min(acceleration, maxTorque) rad/s^2**:
   maxTorque 30 meant ~4 s to spin up. Now `acceleration 1000`.
3. Blade handedness: the left prop is left-handed, so left = -w, right = +w (was reversed: props visibly
   spinning backwards). Reaction-torque sign fixed too. Detected from the mesh in `prop_geometry()`.
4. Props spun about the nacelle bbox centre, ~17 mm off the real hub -> wobble. `centerOfThrust` = real hub.
5. Blur disc was a Cylinder on the wrong axis (tumbling disc). Removed: `fastHelixThreshold 1e9`.
6. Hover CoM put on the true thrust line (was 17 mm off -> constant 1.2 N m pitch-down, 10 deg nose-down hover).

## Open issues / next steps
1. **Run ArduPilot**: `docker pull ghcr.io/iesl-robogames/ardupilot-sitl:latest` (big), then `./start.sh`,
   open `vtol_forest/worlds/arena.wbt`, `scripts/fly_mission.py`. Unverified until run:
   - tilt-servo direction: if pitch diverges on takeoff, set `SERVO3_REVERSED 1` + `SERVO4_REVERSED 1` in
     `docker/talos.parm` (or controllerArgs `--tilt-dir -1` in arena.wbt);
   - ATC_* gains are a starting point - run AUTOTUNE or tune by hand.
2. Rotor blades alias at hover speed (130 rad/s at 30-60 FPS ~ 120 deg/frame, 3 blades -> look nearly still).
   That is real sampling; only motion blur would fix it, which the user did not want.
3. Mass, thrust and torque constants are still estimates (see `docs/DESIGN.md`).
4. Forward flight (wing lift) not modelled; ArduPlane QuadPlane tiltrotor would be the ArduPilot route.

## Environment notes
- Tool env: `python3 -m venv .venv && .venv/bin/pip install cadquery trimesh numpy matplotlib pymavlink`.
- `webots` is the **snap** R2025a; the display is on the Intel GPU (NVIDIA driver not loaded - not needed).
  The snap's Python has no numpy (controllers must not require it).
- Headless test: copy `vtol_forest` to `~/wb_test`, then
  `QT_QPA_PLATFORM=offscreen webots --batch --mode=fast --no-rendering --stdout --stderr worlds/forest.wbt`
  with `controllerArgs ["demo"]` (or `goto X Y Z`) on the Talos. A concurrently open Webots GUI can kill batch runs.
- Regenerate: `tools/build_talos.py` (drone + `controllers/talos_hover/talos_params.py`), `tools/build_forest.py`,
  `tools/build_arena.py --ref <robogames-patchline-2 checkout>`.
- Repo: https://github.com/YasiruRF/talos-vtol (private).
