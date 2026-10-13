"""Talos tiltrotor hover controller (Webots, Python).

Cascaded control, see docs/DESIGN.md:
  position -> velocity -> acceleration -> (thrust, roll/pitch reference) -> attitude -> actuators
Actuators of a two-rotor tiltrotor in hover:
  collective rotor speed    -> thrust (altitude)
  differential rotor speed  -> roll
  collective nacelle tilt   -> pitch (thrust line passes above the CoM) and forward force
  differential nacelle tilt -> yaw

Modes (controllerArgs):
  (none)          take off to 3 m, hold; keyboard teleop in the GUI (see HELP)
  demo            take off, fly a square of waypoints, come back, land (used for headless tests)
  goto X Y Z      take off, fly to (X, Y, Z) in world coordinates and hold
  --log           print state every 0.5 s
"""
import math
import sys

from controller import Keyboard, Robot

# ---- vehicle constants: generated from the CAD by tools/build_talos.py --------------------------
from talos_params import ARM, IXX, IYY, IZZ, KT, MASS, PIVOT_H, SPIN_LEFT, W_MAX  # noqa: E402

G = 9.81
W_IDLE = 25.0
TILT_HOVER = math.pi / 2
TILT_MIN, TILT_MAX = -0.1, 2.0

HELP = """Talos hover controller - keyboard (click the 3D view first):
  arrows       forward/back, left/right       Page Up/Down  climb/descend
  A / D        yaw left/right                 L land     T take off     H return home"""


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, i_lim=0.0):
        self.kp, self.ki, self.kd, self.i_lim = kp, ki, kd, i_lim
        self.i = 0.0

    def __call__(self, err, dt, d_meas=0.0, integrate=True):
        if integrate and self.ki:
            self.i = clamp(self.i + err * dt, -self.i_lim, self.i_lim)
        return self.kp * err + self.ki * self.i - self.kd * d_meas


def att_pid(inertia, wn, zeta=0.8):
    return PID(inertia * wn ** 2, 0.3 * inertia * wn ** 2, 2 * zeta * wn * inertia, i_lim=0.3)


class SmoothRef:
    """Second-order (critically damped) reference filter with velocity limit: smooth setpoint moves."""

    def __init__(self, x, wn, vmax):
        self.x, self.v, self.a, self.wn, self.vmax = x, 0.0, 0.0, wn, vmax

    def __call__(self, target, dt, angle=False):
        err = wrap(target - self.x) if angle else target - self.x
        a = self.wn ** 2 * err - 2 * self.wn * self.v
        v_old = self.v
        self.v = clamp(self.v + a * dt, -self.vmax, self.vmax)
        self.a = (self.v - v_old) / dt
        self.x += self.v * dt
        if angle:
            self.x = wrap(self.x)
        return self.x, self.v


class Talos:
    def __init__(self):
        self.r = Robot()
        self.dt_ms = int(self.r.getBasicTimeStep())
        self.dt = self.dt_ms / 1000.0
        dev = self.r.getDevice
        self.imu, self.gyro, self.gps = dev("imu"), dev("gyro"), dev("gps")
        for s in (self.imu, self.gyro, self.gps):
            s.enable(self.dt_ms)
        self.cam = dev("camera")
        self.cam.enable(4 * self.dt_ms)  # a disabled Webots camera shows a black image
        self.kb = self.r.getKeyboard()
        self.kb.enable(self.dt_ms)
        self.mot = [dev("motor_left"), dev("motor_right")]
        for m in self.mot:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.tilt = [dev("tilt_left"), dev("tilt_right")]
        for t in self.tilt:
            t.setPosition(TILT_HOVER)

        args = sys.argv[1:]
        self.demo = "demo" in args
        self.goto = tuple(float(v) for v in args[args.index("goto") + 1:args.index("goto") + 4]) \
            if "goto" in args else None
        self.log = "--log" in args or self.demo or self.goto is not None

        # Attitude (inner loop). Gains from Kp = I wn^2, Kd = 2 zeta wn I with the estimated inertias
        # IXX/IYY/IZZ; integral terms trim CoM / thrust asymmetries.
        self.roll_pid = att_pid(IXX, wn=6.0)     # -> roll torque (N m)
        self.pitch_pid = att_pid(IYY, wn=4.5)    # -> pitch torque (N m); weaker actuator (short lever)
        self.yaw_pid = att_pid(IZZ, wn=2.5)      # -> yaw torque (N m)
        # translation (outer loops, several times slower than attitude)
        self.z_pid = PID(4.0, 1.2, 0.0, i_lim=2.0)         # vz error -> az
        self.kp_z = 1.4                                    # z error -> vz
        self.kp_xy, self.kv_xy, self.ki_xy = 0.7, 1.2, 0.15
        self.ixy = [0.0, 0.0]

        self.state = "idle"
        self.t = 0.0
        self.home = None
        self.wp = []

    # -------------------------------------------------------------------------------------------
    def sense(self):
        x, y, z = self.gps.getValues()
        vx, vy, vz = self.gps.getSpeedVector()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        p, q, r = self.gyro.getValues()
        return x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r

    def actuate(self, thrust, tau_roll, tau_pitch, tau_yaw, spin=True):
        if not spin:
            for m in self.mot:
                m.setVelocity(0.0)
            for t in self.tilt:
                t.setPosition(TILT_HOVER)
            return
        # Roll: tau_x = ARM * (T_left - T_right).
        tl = thrust / 2 + tau_roll / (2 * ARM)
        tr = thrust / 2 - tau_roll / (2 * ARM)
        wl = math.sqrt(max(tl, 0.0) / KT)
        wr = math.sqrt(max(tr, 0.0) / KT)
        wl, wr = clamp(wl, W_IDLE, W_MAX), clamp(wr, W_IDLE, W_MAX)
        # Rotors counter-rotate as their blade pitch requires: left -w, right +w (see Talos.proto header).
        self.mot[0].setVelocity(SPIN_LEFT * wl)
        self.mot[1].setVelocity(-SPIN_LEFT * wr)
        # Nacelle tilt delta forward of vertical gives, with total thrust T:
        #   pitch torque (nose down +) = PIVOT_H * T * delta_collective
        #   yaw torque = ARM * T * delta_differential  (right forward / left back => yaw left, +)
        tt = max(thrust, 0.3 * MASS * G)
        d_col = clamp(tau_pitch / (PIVOT_H * tt), -0.35, 0.35)
        d_dif = clamp(tau_yaw / (ARM * tt), -0.25, 0.25)
        self.tilt[0].setPosition(clamp(TILT_HOVER - (d_col - d_dif), TILT_MIN, TILT_MAX))
        self.tilt[1].setPosition(clamp(TILT_HOVER - (d_col + d_dif), TILT_MIN, TILT_MAX))

    # -------------------------------------------------------------------------------------------
    def keyboard(self):
        cmd = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw": 0.0}
        k = self.kb.getKey()
        while k != -1:
            if k == Keyboard.UP:
                cmd["vx"] = 2.0
            elif k == Keyboard.DOWN:
                cmd["vx"] = -2.0
            elif k == Keyboard.LEFT:
                cmd["vy"] = 2.0
            elif k == Keyboard.RIGHT:
                cmd["vy"] = -2.0
            elif k == Keyboard.PAGEUP:
                cmd["vz"] = 1.0
            elif k == Keyboard.PAGEDOWN:
                cmd["vz"] = -1.0
            elif k == ord("A"):
                cmd["yaw"] = 0.6
            elif k == ord("D"):
                cmd["yaw"] = -0.6
            elif k == ord("L") and self.state in ("hold", "takeoff"):
                self.state = "land"
                print("landing", flush=True)
            elif k == ord("T") and self.state in ("landed", "idle", "crashed"):
                self.start_takeoff()
            elif k == ord("H") and self.state == "hold":
                self.target[0], self.target[1] = self.home[0], self.home[1]
            k = self.kb.getKey()
        return cmd

    def start_takeoff(self, alt=3.0):
        x, y, z, *_ = self.sense()
        self.home = (x, y, z)
        self.ref_x, self.ref_y = SmoothRef(x, 0.9, 2.0), SmoothRef(y, 0.9, 2.0)
        self.ref_z = SmoothRef(z, 1.0, 0.8)
        self.ref_yaw = SmoothRef(self.imu.getRollPitchYaw()[2], 1.5, 0.6)
        self.target = [x, y, z + alt, self.ref_yaw.x]
        self.z_pid.i = 0.0
        self.ixy = [0.0, 0.0]
        self.spool = 0.0
        self.state = "takeoff"
        print(f"takeoff to {alt:.1f} m", flush=True)

    # -------------------------------------------------------------------------------------------
    def step(self):
        dt = self.dt
        self.t += dt
        x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r = self.sense()
        if any(math.isnan(v) for v in (x, y, z, roll)):
            return
        cmd = self.keyboard()

        if self.state == "idle":
            self.actuate(0, 0, 0, 0, spin=False)
            if self.t > 0.5:
                self.start_takeoff()
                if self.demo:
                    h = self.home
                    self.wp = [(h[0] + 6, h[1], 4.0, 0.0), (h[0] + 6, h[1] + 6, 4.0, 1.57),
                               (h[0], h[1] + 6, 4.0, 3.14), (h[0], h[1], 3.0, 0.0), "land"]
                elif self.goto:
                    self.wp = [self.goto + (0.0,)]
            return
        if self.state != "crashed" and max(abs(roll), abs(pitch)) > math.radians(60):
            self.state = "crashed"  # e.g. hit a tree: cut the motors instead of fighting it on the ground
            print(f"t={self.t:.1f} CRASH at ({x:.2f}, {y:.2f}, {z:.2f}), motors off; press T to retry", flush=True)
        if self.state in ("landed", "crashed"):
            self.actuate(0, 0, 0, 0, spin=False)
            return

        # ---- setpoint management ----
        if self.state == "takeoff":
            self.spool = min(1.0, self.spool + dt / 1.0)  # 1 s rotor spool-up before lifting
            if abs(z - self.target[2]) < 0.15 and abs(vz) < 0.2:
                self.state = "hold"
                print(f"t={self.t:.1f} hold at {z:.2f} m", flush=True)
        if self.state == "hold":
            if self.wp:
                w = self.wp[0]
                if w == "land":
                    self.wp.pop(0)
                    self.state = "land"
                    print(f"t={self.t:.1f} landing", flush=True)
                else:
                    self.target = list(w)
                    if (math.dist((x, y, z), w[:3]) < 0.4 and abs(wrap(yaw - w[3])) < 0.15
                            and math.hypot(vx, vy) < 0.3):
                        print(f"t={self.t:.1f} reached waypoint {w}", flush=True)
                        self.wp.pop(0)
            # keyboard: move the target in the yaw frame
            c, s = math.cos(yaw), math.sin(yaw)
            self.target[0] += (c * cmd["vx"] - s * cmd["vy"]) * dt
            self.target[1] += (s * cmd["vx"] + c * cmd["vy"]) * dt
            self.target[2] = clamp(self.target[2] + cmd["vz"] * dt, 0.8, 30.0)
            self.target[3] = wrap(self.target[3] + cmd["yaw"] * dt)
            if cmd["vx"] or cmd["vy"]:  # teleop: keep the reference close so release stops promptly
                self.target[0] = clamp(self.target[0], x - 1.5, x + 1.5)
                self.target[1] = clamp(self.target[1], y - 1.5, y + 1.5)
        if self.state == "land":
            self.target[2] = self.home[2] - 0.5  # descend through the ground; touchdown detected below
            self.ref_z.vmax = 0.5 if z - self.home[2] > 1.0 else 0.3
            if z - self.home[2] < 0.03 and abs(vz) < 0.1:
                self.state = "landed"
                print(f"t={self.t:.1f} landed at ({x:.2f}, {y:.2f})", flush=True)
                return

        on_ground = self.state in ("takeoff", "land") and z - self.home[2] < 0.05
        zr, vzr = self.ref_z(self.target[2] if self.spool >= 1.0 else z, dt)
        if self.spool < 1.0:
            self.ref_z.x, self.ref_z.v = z, 0.0
        xr, vxr = self.ref_x(self.target[0], dt)
        yr, vyr = self.ref_y(self.target[1], dt)
        yawr, yawrate_r = self.ref_yaw(self.target[3], dt, angle=True)

        # ---- altitude ----
        vz_cmd = vzr + self.kp_z * (zr - z)
        az = self.z_pid(vz_cmd - vz, dt, integrate=not on_ground)
        az = clamp(az, -0.6 * G, 0.8 * G)
        tilt_c = max(math.cos(roll) * math.cos(pitch), 0.7)
        thrust = MASS * (G + az) / tilt_c
        if self.state == "takeoff" and self.spool < 1.0:
            thrust = self.spool * 0.85 * MASS * G  # spool up, stay on the gear
        thrust = clamp(thrust, 0.0, 2 * KT * W_MAX ** 2)

        # ---- horizontal (world frame) -> attitude reference ----
        ex, ey = xr - x, yr - y
        if not on_ground:
            self.ixy[0] = clamp(self.ixy[0] + ex * dt, -2, 2)
            self.ixy[1] = clamp(self.ixy[1] + ey * dt, -2, 2)
        # reference acceleration feed-forward + PI on position/velocity error
        ax = self.ref_x.a + self.kv_xy * (vxr + self.kp_xy * ex - vx) + self.ki_xy * self.ixy[0]
        ay = self.ref_y.a + self.kv_xy * (vyr + self.kp_xy * ey - vy) + self.ki_xy * self.ixy[1]
        c, s = math.cos(yaw), math.sin(yaw)
        af, al = c * ax + s * ay, -s * ax + c * ay        # forward / left in the yaw frame
        lim = 0.3                                        # max ~17 deg bank
        pitch_r = clamp(af / G, -lim, lim)               # nose down (+pitch) to accelerate forward
        roll_r = clamp(-al / G, -lim, lim)               # right wing down (-roll) ... to go left
        if on_ground:
            pitch_r = roll_r = 0.0

        # ---- attitude -> torques ----
        integ = not on_ground
        tau_roll = self.roll_pid(roll_r - roll, dt, d_meas=p, integrate=integ)
        tau_pitch = self.pitch_pid(pitch_r - pitch, dt, d_meas=q, integrate=integ)
        tau_yaw = self.yaw_pid(wrap(yawr - yaw), dt, d_meas=r - yawrate_r, integrate=integ)
        if self.state == "takeoff" and self.spool < 1.0:
            tau_roll = tau_pitch = tau_yaw = 0.0
        self.actuate(thrust, tau_roll, tau_pitch, tau_yaw)

        if self.log and int(self.t / self.dt) % int(0.5 / self.dt) == 0:
            print(f"t={self.t:5.1f} {self.state:7s} pos=({x:6.2f},{y:6.2f},{z:5.2f}) "
                  f"ref=({xr:6.2f},{yr:6.2f},{zr:5.2f}) rpy=({math.degrees(roll):5.1f},"
                  f"{math.degrees(pitch):5.1f},{math.degrees(yaw):6.1f}) T={thrust:5.1f}", flush=True)

    def run(self):
        print(HELP, flush=True)
        while self.r.step(self.dt_ms) != -1:
            self.step()
            if self.state in ("landed", "crashed") and (self.demo or self.goto):
                self.done = getattr(self, "done", 0.0) + self.dt
                if self.done > 3.0:  # settle on the ground, then end the scripted run
                    x, y, z, *_ = self.sense()
                    print(f"end: resting at ({x:.2f}, {y:.2f}, {z:.3f})", flush=True)
                    break


if __name__ == "__main__":
    Talos().run()
