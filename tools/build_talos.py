"""Convert the Talos SolidWorks assembly (STEP) into Webots meshes + protos/Talos.proto.

CAD frame (SolidWorks export): +Z nose, +Y up, +X left, millimetres.
Webots frame (ENU):            +X nose, +Z up, +Y left, metres.   (xw=zc, yw=xc, zw=yc)

Usage: .venv/bin/python tools/build_talos.py [--span 2.0]
"""
import argparse
import pathlib
import numpy as np
import cadquery as cq

ROOT = pathlib.Path(__file__).resolve().parent.parent
STEP = ROOT / "talos/Talos - stl/Talos Assem.STEP"
OUT = ROOT / "vtol_forest/protos"
MESH = OUT / "meshes"

# Assembly instance names -> roles (verified against bounding boxes: NAUO2 = +X = left)
ROLES = {
    "NAUO1": "body", "NAUO2": "nacelle_left", "NAUO3": "nacelle_right",
    "NAUO4": "prop_left", "NAUO5": "prop_right",
    "NAUO6": "gear_left", "NAUO7": "gear_right", "NAUO8": "gear_nose",
}
# Estimated masses (kg) at UAV scale. Body includes wings, fuselage, gear, avionics, battery.
MASS = {"body": 5.6, "nacelle": 0.7, "prop": 0.15}
# Hover thrust per rotor ~ half the weight; kT sized for 2.9:1 max thrust-to-weight.
HOVER_OMEGA = 130.0
MAX_OMEGA = 250.0
Q_OVER_T = 0.05          # torque/thrust ratio (m)


def tessellate(shape, scale, origin_cad):
    verts, tris = shape.tessellate(1.5, 0.3)          # mm, rad
    V = np.array([[p.x, p.y, p.z] for p in verts]) - np.array(origin_cad)
    W = np.column_stack([V[:, 2], V[:, 0], V[:, 1]]) * scale   # CAD -> Webots frame
    return W, np.array(tris)


def write_obj(path, W, T):
    with open(path, "w") as f:
        for v in W:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for t in T:
            f.write(f"f {t[0]+1} {t[1]+1} {t[2]+1}\n")


def cad_to_w(p, origin, scale):
    x, y, z = p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]
    return np.array([z, x, y]) * scale


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--span", type=float, default=2.0, help="target wingspan in metres")
    args = ap.parse_args()

    asm = cq.Assembly.importStep(str(STEP))
    parts = {ROLES[c.name]: c.toCompound() for c in asm.children}
    bb = {k: v.BoundingBox() for k, v in parts.items()}
    body_bb = bb["body"]
    scale = args.span / (body_bb.xmax - body_bb.xmin) / 1.0  # body spans the wings
    print(f"scale = {scale:.6e} m per CAD mm (span {args.span} m)")

    # Pivot of each nacelle: centre of its bounding box (x, y, z) in CAD.
    def centre(b):
        return np.array([(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2])
    pivot = {s: centre(bb[f"nacelle_{s}"]) for s in ("left", "right")}
    # Hub: nacelle centre in x,y; prop disc plane (z) from the prop bbox.
    hub = {s: np.array([pivot[s][0], pivot[s][1], (bb[f"prop_{s}"].zmin + bb[f"prop_{s}"].zmax) / 2])
           for s in ("left", "right")}

    # Robot origin: lateral centre, pivot station (so hover thrust passes through CoM),
    # height = weighted CoM height of the hover configuration.
    body_c = parts["body"].Center()
    z0 = pivot["left"][2]
    mb, mn, mp = MASS["body"], MASS["nacelle"], MASS["prop"]
    y0 = (mb * body_c.y + 2 * mn * pivot["left"][1] + 2 * mp * hub["left"][1]) / (mb + 2 * mn + 2 * mp)
    O = np.array([0.0, y0, z0])
    print(f"body CoM (cad) = {body_c.x:.0f},{body_c.y:.0f},{body_c.z:.0f}; robot origin (cad) = {O}")

    MESH.mkdir(parents=True, exist_ok=True)
    # body (+ gear merged into the same visual mesh) in body frame
    for name in ("body", "gear_left", "gear_right", "gear_nose"):
        W, T = tessellate(parts[name], scale, O)
        write_obj(MESH / f"talos_{name}.obj", W, T)
    for s in ("left", "right"):
        W, T = tessellate(parts[f"nacelle_{s}"], scale, pivot[s])
        write_obj(MESH / f"talos_nacelle_{s}.obj", W, T)
        W, T = tessellate(parts[f"prop_{s}"], scale, pivot[s])   # nacelle frame; Propeller has no translation field
        write_obj(MESH / f"talos_prop_{s}.obj", W, T)

    # ---- numbers for the PROTO -------------------------------------------------
    def box(b, origin):
        lo = cad_to_w([b.xmin, b.ymin, b.zmin], origin, scale)
        hi = cad_to_w([b.xmax, b.ymax, b.zmax], origin, scale)
        mn_, mx_ = np.minimum(lo, hi), np.maximum(lo, hi)
        return (mn_ + mx_) / 2, mx_ - mn_

    def fmt(v):
        return " ".join(f"{x:.4f}" for x in v)

    # Fuselage trunk box (CAD guess from orthographic views) + thin wing box.
    class B:  # tiny bbox helper
        def __init__(s, x0, x1, y0_, y1, z0_, z1):
            s.xmin, s.xmax, s.ymin, s.ymax, s.zmin, s.zmax = x0, x1, y0_, y1, z0_, z1
    fus_c, fus_s = box(B(-800, 800, 0, 1700, -10400, -100), O)
    wing_c, wing_s = box(B(-5800, 5800, 1750, 2100, -6200, -1800), O)
    gear_boxes = {n: box(bb[n], O) for n in ("gear_left", "gear_right", "gear_nose")}
    nac_c, nac_s = {}, {}
    for s in ("left", "right"):
        nac_c[s], nac_s[s] = box(bb[f"nacelle_{s}"], pivot[s])
    anchor = {s: cad_to_w(pivot[s], O, scale) for s in ("left", "right")}
    hubw = {s: cad_to_w(hub[s], pivot[s], scale) for s in ("left", "right")}
    prop_r = max(bb["prop_left"].ymax - bb["prop_left"].ymin, bb["prop_left"].xmax - bb["prop_left"].xmin) / 2 * scale
    nose = cad_to_w([0, 900, 0], O, scale)

    W_total = MASS["body"] + 2 * MASS["nacelle"] + 2 * MASS["prop"]
    kT = (W_total * 9.81 / 2) / HOVER_OMEGA ** 2
    kQ = kT * Q_OVER_T
    print(f"mass {W_total:.2f} kg, kT={kT:.3e}, kQ={kQ:.3e}, max T/W={2 * kT * MAX_OMEGA**2 / (W_total * 9.81):.2f}")
    print("anchor L/R:", anchor["left"], anchor["right"], "hub rel pivot:", hubw["left"], "prop radius", prop_r)

    def pose_box(c, s):
        return f"Pose {{ translation {fmt(c)} children [ Box {{ size {fmt(s)} }} ] }}"

    def appearance(r, g, b, metal=0.3, rough=0.5):
        return f"PBRAppearance {{ baseColor {r} {g} {b} metalness {metal} roughness {rough} }}"

    def mesh_shape(f, app):
        return f"Shape {{ appearance {app} geometry Mesh {{ url \"meshes/{f}\" }} }}"

    DARK = appearance(0.22, 0.24, 0.27)
    BLACK = appearance(0.05, 0.05, 0.05, 0.2, 0.4)

    def nacelle_block(s):
        sgn = "left" if s == "left" else "right"
        sp = 1 if s == "left" else -1
        a = anchor[s]
        return f"""    HingeJoint {{
      jointParameters HingeJointParameters {{
        axis 0 -1 0
        anchor {fmt(a)}
      }}
      device [
        RotationalMotor {{
          name "tilt_{sgn}"
          minPosition -0.1
          maxPosition 1.75
          maxVelocity 2.0
          maxTorque 200
        }}
        PositionSensor {{
          name "tilt_{sgn}_sensor"
        }}
      ]
      endPoint Solid {{
        translation {fmt(a)}
        name "nacelle_{sgn}"
        children [
          {mesh_shape(f'talos_nacelle_{sgn}.obj', DARK)}
          Propeller {{
            shaftAxis 1 0 0
            centerOfThrust {fmt(hubw[s])}
            thrustConstants {kT:.4e} 0
            torqueConstants {sp * -kQ:.4e} 0
            device RotationalMotor {{
              name "motor_{sgn}"
              maxVelocity {MAX_OMEGA}
              maxTorque 30
            }}
            fastHelix Solid {{
              name "fast_helix_{sgn}"
              children [
                Pose {{
                  translation {fmt(hubw[s])}
                  rotation 0 0 1 1.5708
                  children [
                    Shape {{
                      appearance PBRAppearance {{ baseColor 0.1 0.1 0.1 transparency 0.8 metalness 0 roughness 1 }}
                      geometry Cylinder {{ height 0.004 radius {prop_r:.4f} subdivision 24 }}
                      castShadows FALSE
                    }}
                  ]
                }}
              ]
            }}
            slowHelix Solid {{
              name "slow_helix_{sgn}"
              children [
                {mesh_shape(f'talos_prop_{sgn}.obj', BLACK)}
              ]
              physics Physics {{ density -1 mass {MASS['prop']} }}
            }}
          }}
        ]
        boundingObject {pose_box(nac_c[s], nac_s[s])}
        physics Physics {{
          density -1
          mass {MASS['nacelle']}
        }}
      }}
    }}"""

    proto = f"""#VRML_SIM R2025a utf8
# Talos tiltrotor UAV, generated by tools/build_talos.py from the SolidWorks assembly. DO NOT EDIT BY HAND.
# Body frame: +x nose, +y left, +z up, origin at the hover centre of mass. Nacelle tilt: 0 = airplane, pi/2 = hover.
# Rotor motors: motor_left / motor_right (velocity control, counter-rotating), tilt_left / tilt_right (position control).
PROTO Talos [
  field SFVec3f    translation  0 0 0.2
  field SFRotation rotation     0 0 1 0
  field SFString   name         "Talos"
  field SFString   controller   "talos_hover"
  field MFString   controllerArgs []
  field SFBool     supervisor   FALSE
  field SFBool     synchronization TRUE
  field SFFloat    bodyMass     {MASS['body']}
]
{{
  Robot {{
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    supervisor IS supervisor
    synchronization IS synchronization
    children [
      Shape {{ appearance {DARK} geometry Mesh {{ url "meshes/talos_body.obj" }} }}
      Shape {{ appearance {BLACK} geometry Mesh {{ url "meshes/talos_gear_left.obj" }} }}
      Shape {{ appearance {BLACK} geometry Mesh {{ url "meshes/talos_gear_right.obj" }} }}
      Shape {{ appearance {BLACK} geometry Mesh {{ url "meshes/talos_gear_nose.obj" }} }}
      InertialUnit {{ name "imu" }}
      Gyro {{ name "gyro" }}
      Accelerometer {{ name "accelerometer" }}
      GPS {{ name "gps" }}
      Compass {{ name "compass" }}
      Camera {{
        translation {fmt(nose)}
        name "camera"
        width 640
        height 360
        fieldOfView 1.2
      }}
{nacelle_block('left')}
{nacelle_block('right')}
    ]
    boundingObject Group {{
      children [
        {pose_box(fus_c, fus_s)}
        {pose_box(wing_c, wing_s)}
        {pose_box(*gear_boxes['gear_left'])}
        {pose_box(*gear_boxes['gear_right'])}
        {pose_box(*gear_boxes['gear_nose'])}
      ]
    }}
    physics Physics {{
      density -1
      mass IS bodyMass
      centerOfMass [ 0 0 0 ]
    }}
  }}
}}
"""
    (OUT / "Talos.proto").write_text(proto)
    print("wrote", OUT / "Talos.proto")


if __name__ == "__main__":
    main()
