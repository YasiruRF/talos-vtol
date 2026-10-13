"""Convert the Talos SolidWorks assembly (STEP) into Webots meshes + protos/Talos.proto.

CAD frame (SolidWorks export): +Z nose, +Y up, +X left, millimetres.
Webots frame (ENU):            +X nose, +Z up, +Y left, metres.   (xw=zc, yw=xc, zw=yc)

Every B-rep face is tessellated on its own, so
  * each face gets a material (the STEP carries no colours; the mapping below reproduces the SolidWorks
    renders in talos/Talos/*.JPG: grey hull, chrome trim, glass canopy, belly lights, red nacelle lights...)
  * vertex normals are smoothed inside a face only: curved surfaces look smooth, edges stay crisp.
Mass properties come from the CAD solids (uniform density scaled to the estimated masses).

Outputs: vtol_forest/protos/Talos.proto, vtol_forest/protos/meshes/*.obj,
         vtol_forest/controllers/talos_hover/talos_params.py (vehicle constants for the controller)

Usage: .venv/bin/python tools/build_talos.py [--span 2.0]
"""
import argparse
import pathlib
from collections import defaultdict

import cadquery as cq
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

ROOT = pathlib.Path(__file__).resolve().parent.parent
STEP = ROOT / "talos/Talos - stl/Talos Assem.STEP"
OUT = ROOT / "vtol_forest/protos"
MESH = OUT / "meshes"
PARAMS = ROOT / "vtol_forest/controllers/talos_hover/talos_params.py"

# Assembly instance names -> roles (verified against bounding boxes: NAUO2 = +X = left)
ROLES = {
    "NAUO1": "body", "NAUO2": "nacelle_left", "NAUO3": "nacelle_right",
    "NAUO4": "prop_left", "NAUO5": "prop_right",
    "NAUO6": "gear_left", "NAUO7": "gear_right", "NAUO8": "gear_nose",
}
# Estimated masses (kg) at UAV scale. Body includes wings, fuselage, gear, avionics, battery.
MASS = {"body": 5.6, "nacelle": 0.7, "prop": 0.15}
# Hover thrust per rotor = half the weight at HOVER_OMEGA; max thrust-to-weight is printed by main().
HOVER_OMEGA = 130.0
MAX_OMEGA = 250.0
Q_OVER_T = 0.05          # torque/thrust ratio (m)
# Propeller motors run kinematically: Webots ramps their speed at min(acceleration, maxTorque) rad/s^2,
# so maxTorque must be large or the rotors take seconds to spin up (this was the "no lift" bug).
ROTOR_ACCEL = 1000.0     # rad/s^2: ~0.13 s from 0 to hover speed

TESS_TOL, TESS_ANG = 0.8, 0.12      # visual tessellation (CAD mm, rad)
COLL_TOL, COLL_ANG = 8.0, 0.5       # collision trimesh

# ---- materials (PBR) -----------------------------------------------------------------------------
MATERIALS = {
    "hull": "baseColor 0.43 0.45 0.48 metalness 0.35 roughness 0.42",
    "chrome": "baseColor 0.93 0.94 0.96 metalness 1 roughness 0.1",
    "glass": "baseColor 0.82 0.86 0.92 metalness 0.1 roughness 0.12 emissiveColor 0.35 0.38 0.42",
    "dark": "baseColor 0.07 0.07 0.08 metalness 0.3 roughness 0.55",
    "light_white": "baseColor 1 1 1 metalness 0 roughness 0.3 emissiveColor 1 0.97 0.9 emissiveIntensity 2",
    "light_red": "baseColor 0.9 0.05 0.05 metalness 0 roughness 0.3 emissiveColor 1 0.05 0.03 emissiveIntensity 3",
    "red_glow": "baseColor 0.35 0.04 0.04 metalness 0.2 roughness 0.5 emissiveColor 0.7 0.03 0.02",
    "metal_dark": "baseColor 0.16 0.16 0.17 metalness 0.8 roughness 0.3",
    "gear": "baseColor 0.55 0.56 0.58 metalness 0.85 roughness 0.25",
    "spinner": "baseColor 0.02 0.02 0.02 metalness 0.4 roughness 0.12",
    "blade": "baseColor 0.07 0.07 0.08 metalness 0.35 roughness 0.38",
}

# Fuselage faces (NAUO1 B-rep face indices), identified against the SolidWorks renders.
BODY_FACES = {
    # chrome trim: nose bevels around the canopy deck + both top edges back to the tail
    "chrome": [69, 70, 71, 72, 73, 74, 75, 86, 195, 196, 197, 198, 199, 200, 201, 212, 258, 273],
    "glass": [121],                                                    # canopy window
    "dark": [114, 115, 116, 117, 118, 119, 120, 240, 241, 242, 243, 244,   # canopy frame bevels
             0, 2, 122, 123,                                               # oval side vents (left)
             278, 129, 130, 131, 279, 274, 256, 253, 254, 275, 255,        # belly light bays (walls)
             277, 136, 135, 134, 276, 133],
    "light_white": [132, 257, 137],                                    # belly lights
}


def mirror_faces(rows, ids):
    """Add the mirror image (x -> -x in CAD) of each face: the airframe is symmetric."""
    C = np.array([r["c"] for r in rows])
    A = np.array([r["area"] for r in rows])
    out = set(ids)
    for i in ids:
        d = np.linalg.norm(C - C[i] * [-1, 1, 1], axis=1) + 1e3 * np.abs(A - A[i]) / max(A[i], 1.0)
        out.add(int(np.argmin(d)))
    return out


# ---- geometry helpers ----------------------------------------------------------------------------
def to_w(V, origin, scale):
    V = np.asarray(V, float) - np.asarray(origin, float)
    return np.column_stack([V[:, 2], V[:, 0], V[:, 1]]) * scale   # proper rotation: keeps winding


def cad_to_w(p, origin, scale):
    return to_w([p], origin, scale)[0]


def face_rows(shape, tol=TESS_TOL, ang=TESS_ANG):
    rows = []
    for f in shape.Faces():
        verts, tris = f.tessellate(tol, ang)   # keep empty faces too: list index == B-rep face index
        c = f.Center()
        try:
            n = f.normalAt(c)
        except Exception:
            n = cq.Vector(0, 0, 0)
        rows.append(dict(type=f.geomType(), area=f.Area(), c=(c.x, c.y, c.z), n=(n.x, n.y, n.z),
                         V=np.array([[p.x, p.y, p.z] for p in verts]).reshape(-1, 3),
                         T=np.array(tris, int).reshape(-1, 3)))
    return rows


def smooth_normals(W, T):
    a, b, c = W[T[:, 0]], W[T[:, 1]], W[T[:, 2]]
    fn = np.cross(b - a, c - a)                      # area-weighted
    N = np.zeros_like(W)
    for k in range(3):
        np.add.at(N, T[:, k], fn)
    ln = np.linalg.norm(N, axis=1, keepdims=True)
    return N / np.where(ln == 0, 1, ln)


def write_obj(path, groups):
    """groups: list of (W, T) - each group keeps its own vertices/normals (no smoothing across faces)."""
    with open(path, "w") as f:
        base = 1
        for W, T in groups:
            N = smooth_normals(W, T)
            f.writelines(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n" for v in W)
            f.writelines(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n" for n in N)
            f.writelines(f"f {t[0]+base}//{t[0]+base} {t[1]+base}//{t[1]+base} {t[2]+base}//{t[2]+base}\n"
                         for t in T)
            base += len(W)


def write_part(name, rows, mat_of, origin, scale):
    """Write one OBJ per material for a part. Returns [(material, filename)]."""
    groups = defaultdict(list)
    for i, r in enumerate(rows):
        if len(r["T"]) == 0:
            continue
        groups[mat_of(i, r)].append((to_w(r["V"], origin, scale), r["T"]))
    out = []
    for mat, g in sorted(groups.items()):
        # Webots only casts shadows from meshes under 21845 triangles: split big groups into chunks.
        chunks, cur, n = [], [], 0
        for W, T in g:
            if cur and n + len(T) > 20000:
                chunks.append(cur)
                cur, n = [], 0
            cur.append((W, T))
            n += len(T)
        chunks.append(cur)
        for k, chunk in enumerate(chunks):
            fn = f"talos_{name}_{mat}{'' if len(chunks) == 1 else f'_{k}'}.obj"
            write_obj(MESH / fn, chunk)
            out.append((mat, fn))
    return out


def merged(rows, origin, scale):
    Ws, Ts, base = [], [], 0
    for r in rows:
        Ws.append(to_w(r["V"], origin, scale))
        Ts.append(r["T"] + base)
        base += len(r["V"])
    return np.vstack(Ws), np.vstack(Ts)


def prop_geometry(W, T):
    """Hub (area centroid), tip radius and blade handedness of a prop mesh whose shaft is the x axis.

    hand = +1: right-handed blades (x grows with the angle around +x) -> must spin +w to push air to -x,
    i.e. to give thrust along +x. hand = -1: must spin -w.
    """
    a, b, c = W[T[:, 0]], W[T[:, 1]], W[T[:, 2]]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    hub = ((a + b + c) / 3 * area[:, None]).sum(0) / area.sum()
    y, z = W[:, 1] - hub[1], W[:, 2] - hub[2]
    r, th = np.hypot(y, z), np.arctan2(z, y)
    sel = (r > 0.3 * r.max()) & (r < 0.9 * r.max())
    slopes = []
    for centre in np.linspace(-np.pi, np.pi, 72, endpoint=False):
        d = (th[sel] - centre + np.pi) % (2 * np.pi) - np.pi
        m = np.abs(d) < 0.2
        if m.sum() >= 6:
            slopes.append(np.polyfit(d[m], W[sel, 0][m], 1)[0])
    return hub, r.max(), int(np.sign(np.median(slopes)))


def mass_props(shape, mass, origin, scale):
    """CoM (Webots frame, m) and inertia tensor about the CoM (kg m^2) of a uniform-density solid."""
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, g)
    vol = g.Mass()
    c = g.CentreOfMass()
    M = g.MatrixOfInertia()
    I_cad = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * (mass / vol) * scale ** 2
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)        # CAD -> Webots axes
    return cad_to_w([c.X(), c.Y(), c.Z()], origin, scale), R @ I_cad @ R.T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--span", type=float, default=2.0, help="target wingspan in metres")
    args = ap.parse_args()

    asm = cq.Assembly.importStep(str(STEP))
    parts = {ROLES[c.name]: c.toCompound() for c in asm.children}
    bb = {k: v.BoundingBox() for k, v in parts.items()}
    scale = args.span / (bb["body"].xmax - bb["body"].xmin)          # body spans the wings
    print(f"scale = {scale:.6e} m per CAD mm (span {args.span} m)")

    # Pivot of each nacelle: centre of its bounding box (x, y, z) in CAD.
    def centre(b):
        return np.array([(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2])
    pivot = {s: centre(bb[f"nacelle_{s}"]) for s in ("left", "right")}

    # Robot origin: lateral centre, pivot station (so hover thrust passes ~through the CoM),
    # height = mass-weighted height of body + nacelles.
    body_c = parts["body"].Center()
    mb, mn = MASS["body"], MASS["nacelle"] + MASS["prop"]
    O = np.array([0.0, (mb * body_c.y + 2 * mn * pivot["left"][1]) / (mb + 2 * mn), pivot["left"][2]])

    rows = {k: face_rows(v) for k, v in parts.items()}
    MESH.mkdir(parents=True, exist_ok=True)
    for old in MESH.glob("talos_*.obj"):
        old.unlink()

    # ---- body ----
    body_mat = {}
    for mat, ids in BODY_FACES.items():
        for i in mirror_faces(rows["body"], ids):
            body_mat[i] = mat
    shapes = {"body": write_part("body", rows["body"], lambda i, r: body_mat.get(i, "hull"), O, scale)}
    for g in ("gear_left", "gear_right", "gear_nose"):
        shapes[g] = write_part(g, rows[g], lambda i, r: "gear", O, scale)
    Wc, Tc = merged(face_rows(parts["body"], COLL_TOL, COLL_ANG), O, scale)
    write_obj(MESH / "talos_body_collision.obj", [(Wc, Tc)])

    # ---- nacelles + props (nacelle frame: origin at the tilt pivot) ----
    prop = {}
    for s in ("left", "right"):
        nr = rows[f"nacelle_{s}"]
        # The nacelle is a duct: two half-cylinder bore faces, closed at the front by a plate that carries
        # the red light (seen from below in hover). The small cylinder at the front is the motor boss.
        bore = [i for i, r in enumerate(nr) if r["type"] == "CYLINDER" and r["area"] > 0.5 * max(x["area"] for x in nr)]
        bz = max(nr[i]["V"][:, 2].max() for i in bore)                  # bore front end (CAD z)
        bc = np.mean([nr[i]["c"] for i in bore], axis=0)
        zmax = max(r["V"][:, 2].max() for r in nr)

        def nac_mat(i, r, bore=bore, bz=bz, bc=bc, zmax=zmax):
            if i in bore:
                return "red_glow"
            if r["type"] == "PLANE" and abs(r["n"][2]) > 0.9 and abs(r["c"][2] - bz) < 30 \
                    and np.hypot(r["c"][0] - bc[0], r["c"][1] - bc[1]) < 400:
                return "light_red"
            if r["V"][:, 2].min() > zmax - 260:                          # motor boss in front of the body
                return "metal_dark"
            return "hull"
        shapes[f"nacelle_{s}"] = write_part(f"nacelle_{s}", nr, nac_mat, pivot[s], scale)

        pr = rows[f"prop_{s}"]
        Wp, Tp = merged(pr, pivot[s], scale)    # nacelle frame; Propeller has no translation field
        prop[s] = prop_geometry(Wp, Tp)
        hub, R = prop[s][0], prop[s][1]

        def prop_mat(i, r, hub=hub, R=R):
            W = to_w(r["V"], pivot[s], scale)
            rr = np.hypot(W[:, 1] - hub[1], W[:, 2] - hub[2]).max()
            return "blade" if rr > 0.3 * R else "spinner"
        shapes[f"prop_{s}"] = write_part(f"prop_{s}", pr, prop_mat, pivot[s], scale)

    # ---- numbers for the PROTO ----
    def box(b, origin):
        lo = cad_to_w([b.xmin, b.ymin, b.zmin], origin, scale)
        hi = cad_to_w([b.xmax, b.ymax, b.zmax], origin, scale)
        mn_, mx_ = np.minimum(lo, hi), np.maximum(lo, hi)
        return (mn_ + mx_) / 2, mx_ - mn_

    def fmt(v):
        return " ".join(f"{x:.4f}" for x in v)

    gear_boxes = {n: box(bb[n], O) for n in ("gear_left", "gear_right", "gear_nose")}
    nac_c, nac_s = {}, {}
    for s in ("left", "right"):
        nac_c[s], nac_s[s] = box(bb[f"nacelle_{s}"], pivot[s])
    anchor = {s: cad_to_w(pivot[s], O, scale) for s in ("left", "right")}
    # The helices spin about the shaft axis through centerOfThrust, so that must be the real prop hub.
    hubw = {s: prop[s][0] for s in ("left", "right")}
    prop_r = prop["left"][1]
    spin = {s: prop[s][2] for s in ("left", "right")}  # rotor speed sign that gives thrust along +shaft
    assert spin["left"] == -spin["right"], "props are expected to be mirrored (counter-rotating)"
    # Camera just ahead of the nose tip (inside the nose shell it renders the hull's back faces = black).
    Wb, _ = merged(rows["body"], O, scale)
    tip = Wb[Wb[:, 0] > Wb[:, 0].max() - 0.015]
    nose = np.array([Wb[:, 0].max() + 0.012, 0.0, tip[:, 2].mean()])

    # ---- mass properties from the CAD solids ----
    W_total = MASS["body"] + 2 * (MASS["nacelle"] + MASS["prop"])
    com_b, I_b = mass_props(parts["body"], MASS["body"], O, scale)
    nac = {}
    for s in ("left", "right"):
        c_n, I_n = mass_props(parts[f"nacelle_{s}"], MASS["nacelle"], pivot[s], scale)
        c_p, I_p = mass_props(parts[f"prop_{s}"], MASS["prop"], pivot[s], scale)
        m = MASS["nacelle"] + MASS["prop"]
        c = (MASS["nacelle"] * c_n + MASS["prop"] * c_p) / m
        I = I_n + I_p
        for mm, cc in ((MASS["nacelle"], c_n), (MASS["prop"], c_p)):  # parallel axis to the joint CoM
            d = cc - c
            I = I + mm * (d @ d * np.eye(3) - np.outer(d, d))
        nac[s] = (c, I)
    # Balance: put the hover CoM on the hover thrust line (battery placement). At tilt pi/2 a nacelle-frame
    # point p maps to body x = anchor_x - p_z, so the thrust line sits at x_t = -hub_z.
    m_nac = MASS["nacelle"] + MASS["prop"]
    x_t = -hubw["left"][2]
    x_nac = -nac["left"][0][2]
    body_com_x = (W_total * x_t - 2 * m_nac * x_nac) / MASS["body"]
    # Height of the hover CoM above the robot origin, and the pitch lever of the tilted thrust.
    nac_hover_z = anchor["left"][2] + nac["left"][0][0]
    com_z = (MASS["body"] * com_b[2] + 2 * m_nac * nac_hover_z) / W_total
    body_com = np.array([body_com_x, 0.0, com_b[2]])
    # Whole-vehicle inertia in hover (about the vehicle CoM), for the controller.
    Rh = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float)   # nacelle frame -> body at tilt pi/2
    vc = np.array([x_t, 0.0, com_z])
    I_tot = I_b + MASS["body"] * ((body_com - vc) @ (body_com - vc) * np.eye(3) - np.outer(body_com - vc, body_com - vc))
    for s in ("left", "right"):
        c, I = nac[s]
        p = anchor[s] + Rh @ c - vc
        I_tot = I_tot + Rh @ I @ Rh.T + m_nac * (p @ p * np.eye(3) - np.outer(p, p))

    kT = (W_total * 9.81 / 2) / HOVER_OMEGA ** 2
    kQ = kT * Q_OVER_T
    print(f"mass {W_total:.2f} kg, kT={kT:.3e}, kQ={kQ:.3e}, max T/W={2 * kT * MAX_OMEGA**2 / (W_total * 9.81):.2f}")
    print("anchor L/R:", anchor["left"].round(4), anchor["right"].round(4), "hub:", hubw["left"].round(4),
          "prop radius", round(prop_r, 4))
    print("rotor spin sign for thrust: left", spin["left"], "right", spin["right"])
    print(f"hover thrust line x = {x_t:.4f} m, body CoM = {body_com.round(4)}, vehicle CoM z = {com_z:.4f}")
    print("hover inertia diag (kg m^2):", np.diag(I_tot).round(3))
    for k, v in shapes.items():
        print(f"  {k}: {', '.join(m for m, _ in v)}")

    PARAMS.write_text(f'''"""Vehicle constants, generated by tools/build_talos.py. DO NOT EDIT BY HAND."""
MASS = {W_total:.4f}            # kg
KT = {kT:.6e}         # thrust = KT * w^2 per rotor (N)
ARM = {anchor["left"][1]:.4f}             # lateral rotor distance from the centreline (m)
PIVOT_H = {anchor["left"][2] - com_z:.4f}         # nacelle pivot height above the hover CoM (m): pitch lever of the tilted thrust
SPIN_LEFT = {float(spin["left"]):.1f}         # motor_left speed sign that produces thrust (motor_right: opposite)
W_MAX = {MAX_OMEGA:.1f}
IXX, IYY, IZZ = {I_tot[0, 0]:.4f}, {I_tot[1, 1]:.4f}, {I_tot[2, 2]:.4f}   # hover inertia about the CoM (kg m^2)
''')

    def pose_box(c, s):
        return f"Pose {{ translation {fmt(c)} children [ Box {{ size {fmt(s)} }} ] }}"

    def shape_list(part, indent):
        pad = " " * indent
        return "\n".join(f'{pad}Shape {{ appearance PBRAppearance {{ {MATERIALS[m]} }} geometry Mesh {{ url "meshes/{fn}" }} }}'
                         for m, fn in shapes[part])

    def inertia(I):
        return f"inertiaMatrix [ {I[0, 0]:.5f} {I[1, 1]:.5f} {I[2, 2]:.5f}, {I[0, 1]:.5f} {I[0, 2]:.5f} {I[1, 2]:.5f} ]"

    def nacelle_block(s):
        sp = spin[s]
        a = anchor[s]
        c, I = nac[s]
        return f"""      HingeJoint {{
        jointParameters HingeJointParameters {{
          axis 0 -1 0
          anchor {fmt(a)}
        }}
        device [
          RotationalMotor {{
            name "tilt_{s}"
            minPosition -0.1
            maxPosition 2.0
            maxVelocity 6.0
            maxTorque 200
            controlPID 40 0 0
          }}
          PositionSensor {{
            name "tilt_{s}_sensor"
          }}
        ]
        endPoint Solid {{
          translation {fmt(a)}
          name "nacelle_{s}"
          children [
{shape_list(f"nacelle_{s}", 12)}
            Propeller {{
              shaftAxis 1 0 0
              centerOfThrust {fmt(hubw[s])}
              # thrust = k w|w| along +shaft: the sign of k matches the blade handedness (motor speed sign).
              # Reaction torque on the nacelle = -kQ w|w| about the shaft, i.e. opposite to the rotation.
              thrustConstants {sp * kT:.4e} 0
              torqueConstants {kQ:.4e} 0
              # The real blades are always drawn, spinning at the true rotor speed (no blur-disc swap).
              fastHelixThreshold 1e9
              device RotationalMotor {{
                name "motor_{s}"
                maxVelocity {MAX_OMEGA}
                maxTorque {ROTOR_ACCEL}
                acceleration {ROTOR_ACCEL}
              }}
              slowHelix Solid {{
                name "prop_{s}"
                children [
{shape_list(f"prop_{s}", 18)}
                ]
              }}
            }}
          ]
          boundingObject {pose_box(nac_c[s], nac_s[s])}
          # Prop mass lumped into the nacelle (Propeller helices are moved kinematically).
          physics Physics {{
            density -1
            mass {m_nac}
            centerOfMass [ {fmt(c)} ]
            {inertia(I)}
          }}
        }}
      }}"""

    proto = f"""#VRML_SIM R2025a utf8
# Talos tiltrotor UAV, generated by tools/build_talos.py from the SolidWorks assembly. DO NOT EDIT BY HAND.
# Body frame: +x nose, +y left, +z up. Nacelle tilt: 0 = airplane, pi/2 = hover.
# Rotor motors: motor_left / motor_right (velocity control, counter-rotating), tilt_left / tilt_right (position control).
# Thrust needs motor_left speed {'+' if spin['left'] > 0 else '-'}w, motor_right {'+' if spin['right'] > 0 else '-'}w (matches the blade pitch).
# Prop diameter {2 * prop_r:.2f} m, span {args.span:.2f} m, mass {W_total:.2f} kg.
# keywords: robot/flying
PROTO Talos [
  field SFVec3f    translation  0 0 0.3
  field SFRotation rotation     0 0 1 0
  field SFString   name         "Talos"
  field SFString   controller   "talos_hover"
  field MFString   controllerArgs []
  field SFBool     supervisor   FALSE
  field SFBool     synchronization TRUE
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
{shape_list("body", 6)}
{shape_list("gear_left", 6)}
{shape_list("gear_right", 6)}
{shape_list("gear_nose", 6)}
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
        near 0.02
      }}
{nacelle_block('left')}
{nacelle_block('right')}
    ]
    # Collision: the real airframe (fuselage, wings, tails) as a trimesh + boxes for the landing gear.
    boundingObject Group {{
      children [
        Mesh {{ url "meshes/talos_body_collision.obj" }}
        {pose_box(*gear_boxes['gear_left'])}
        {pose_box(*gear_boxes['gear_right'])}
        {pose_box(*gear_boxes['gear_nose'])}
      ]
    }}
    physics Physics {{
      density -1
      mass {MASS['body']}
      # CoM x placed on the hover thrust line (battery position); inertia from the CAD solid.
      centerOfMass [ {fmt(body_com)} ]
      {inertia(I_b)}
      damping Damping {{ linear 0.05 angular 0.3 }}
    }}
  }}
}}
"""
    (OUT / "Talos.proto").write_text(proto)
    print("wrote", OUT / "Talos.proto", "and", PARAMS)


if __name__ == "__main__":
    main()
