# Handover (written 2026-10-13)

Goal from the user: a Webots **forest** environment plus a Webots project of their **VTOL drone** from the
SolidWorks files, with simple physics and a flyable tiltrotor (hover + nacelle tilt, simple thrust model).

## Decisions made (don't re-ask)
- Drone = **Talos tiltrotor** (`talos/`). The earlier "FH 370" quad-VTOL files were abandoned (their STEP only
  held flat rib plates, not the airframe).
- **UAV scale, ~2 m span**, mass **estimated** (7.3 kg) — user said "estimate for me".
- Flight model: **hover + tilt, simple thrust model** (Webots `Propeller`); user later also wanted forward flight left open.
- Forest: mixed trees, medium density, flat ground, clearing at the origin. Project folder `vtol_forest/`.
- User asked for props/nacelles as separate movable parts (done).

## Status
| Item | State |
|---|---|
| Forest world | written; loads in a headless run with no PROTO errors after the fixes below |
| STEP -> meshes -> `Talos.proto` | done, `tools/build_talos.py` |
| Hover controller | **NOT written** (`controllers/talos_hover/` empty); world currently points at `talos_test` |
| Flight verified | **NO** — see issue 1 |

## Open issues (in priority order)
1. **No lift observed.** Headless smoke test (`controllers/talos_test`, nacelles at pi/2, rotors 130 rad/s from
   t=1 s) gave the same z trajectory (0.253 -> 0.264 m) for both rotor-sign settings, i.e. the motors seem to produce
   no thrust. Check: does `Propeller` need to be a child of the *hinge endPoint Solid with Physics* (it is), does the
   `slowHelix` `Physics` interfere, are `thrustConstants` sign/axis right (Mavic 2 uses negative constants with
   positive velocities), does `motor.getVelocity()` actually reach 130? Print motor velocity and compare with
   Webots' `Mavic_2_pro.proto` Propeller setup. Fix in `tools/build_talos.py`, then regenerate.
2. **User sees no 3D rendering in the Webots GUI.** Likely environmental, not the world:
   - `nvidia-smi` fails on the user's machine (driver not loaded) -> OpenGL may be falling back / failing.
   - Webots is the **snap** (R2025a rev 27). Snap cannot read `/media/...` volumes or hidden dirs in `$HOME`
     (headless run printed "Could not open file"). The user plans to move the project to a normal location.
   - Try: project under `~/` (non-hidden), `webots` from a native install instead of snap, Wayland vs X11
     (`QT_QPA_PLATFORM=xcb`), software GL (`LIBGL_ALWAYS_SOFTWARE=1`), and check Tools > Preferences > OpenGL
     (disable ambient occlusion / anti-aliasing). Confirm Internet access: first load downloads PROTOs/textures.
   - Headless testing here used: `QT_QPA_PLATFORM=offscreen webots --batch --mode=fast --no-rendering --stdout --stderr <world>` from a copy in `~/wb_test`
     (Xvfb does not work with the snap: missing libxcb-cursor).
3. Forest is flat; trees have no collision (Forest PROTO design).
4. Mass, thrust and torque constants are guesses (see `docs/DESIGN.md`); replace with real data if available.

## Next steps
1. Fix issue 1 (thrust), verify hover lift with `talos_test`.
2. Write `controllers/talos_hover/talos_hover.py` (Python): cascaded PID per `docs/DESIGN.md`, take off to ~3 m,
   hold position, optionally follow waypoints; then set `controller "talos_hover"` in `worlds/forest.wbt`.
3. Optional: transition to forward flight (wing lift model), uneven terrain with matching trees, camera feed.

## Environment notes
- Tool env: `python3 -m venv .venv && .venv/bin/pip install cadquery trimesh numpy matplotlib` (the committed `.venv` is
  git-ignored; a venv moved between directories breaks its `pip` shebang — recreate it).
- `webots` is `/snap/bin/webots`, R2025a. Controllers are Python 3.10.
- Repo: https://github.com/YasiruRF/talos-vtol (private).
