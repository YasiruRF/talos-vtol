# Design notes

## CAD -> Webots conversion
- Source: `talos/Talos - stl/Talos Assem.STEP` (SolidWorks 2019 assembly export, millimetres).
- CAD frame: +Z nose, +Y up, +X left. Webots (ENU) frame: x=Zc, y=Xc, z=Yc (a proper rotation).
- Assembly instances (verified from bounding boxes): NAUO1 fuselage+wings+tails, NAUO2/3 left/right
  engine nacelle, NAUO4/5 left/right 3-blade prop, NAUO6/7 main gear L/R, NAUO8 nose gear.
- The CAD is in "airplane" configuration. Nacelle pivot = centre of nacelle bounding box; prop hub sits
  at the nacelle's forward end.
- Scale: wingspan in the CAD is 11.2 m; the user chose UAV size, so `--span 2.0` => 1.778e-4 m per mm.
  Props end up ~1.19 m diameter.

## Robot model (`Talos.proto`, generated)
- Robot body mesh + gear meshes; `centerOfMass` forced to the origin (assumes battery/payload placed so
  the hover CoM sits on the nacelle pivot station).
- Each nacelle: `HingeJoint` (axis `0 -1 0`, so positive = nose up) with `RotationalMotor tilt_*`;
  inside the nacelle Solid a Webots `Propeller` (shaft axis x) with `RotationalMotor motor_*`.
  `Propeller` has no `translation` field, so prop meshes are exported in the nacelle frame and the hub offset
  is given through `centerOfThrust`.
- `fastHelix` = translucent disc, `slowHelix` = prop mesh.
- Collision: boxes (fuselage trunk, wing, three gear feet, nacelles). Trees have no collision.

## Estimated physical parameters (assumptions, not from the CAD)
| Item | Value |
|---|---|
| Body (fuselage, wings, gear, avionics, battery) | 5.6 kg |
| Nacelle (motor etc.), each | 0.7 kg |
| Prop, each | 0.15 kg |
| Total | 7.3 kg |
| Hover rotor speed | 130 rad/s (kT = 2.119e-3 N/(rad/s)^2) |
| Max rotor speed | 250 rad/s (max thrust-to-weight ~3.7) |
| Torque/thrust ratio | 0.05 m (kQ = 1.059e-4) |

## Hover control (`controllers/talos_hover`)
2 rotors only, so: roll = differential rotor speed; yaw = differential nacelle tilt;
pitch/forward motion = collective nacelle tilt (rotors are above the CoM in hover, so tilting gives a
pitching moment as well as horizontal force); altitude = collective rotor speed. Cascaded PID,
inputs from `imu`, `gyro`, `gps`. Gains: Kp = I wn^2, Kd = 2 zeta wn I with the CAD inertias
(`talos_params.py`); smooth (2nd-order) references for takeoff, waypoints and landing.

## ArduPilot (`docker/`, `controllers/talos_ardupilot`)
ArduCopter BiCopter frame: SERVO1/2 = ThrottleLeft/Right -> rotors (thrust linearised, w = sqrt(u) W_MAX),
SERVO3/4 = TiltMotorLeft/Right -> nacelles (0.5 = vertical, +-0.5 rad throw). SITL webots-python UDP protocol,
lock-step at the world's 2 ms basic time step.

## World
`forest.wbt`: 400x400 m grass floor (flat on purpose - Forest PROTO trees sit at fixed height),
4 `Forest` blocks (density 0.012 /m^2, random tree types, 7-14 m high) around a 40x40 m clearing,
`noon_cloudy_countryside` HDR sky. PROTOs are fetched from the `R2025a` tag on GitHub at load time.
