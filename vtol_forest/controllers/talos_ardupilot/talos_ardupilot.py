"""Talos <-> ArduPilot SITL bridge (Webots controller, Python).

Implements the ArduPilot SITL "webots-python" protocol (sim_vehicle.py --model webots-python):
  Webots -> SITL  UDP 127.0.0.1:9003+10*i : 16 doubles
      time, gyro[3], accel[3], roll/pitch/yaw[3], velocity[3], position[3]   (FLU/ENU -> FRD/NED)
  SITL -> Webots  UDP 0.0.0.0:9002+10*i   : 16 floats, servo outputs (PWM-1000)/1000, i.e. 0..1
SITL runs in lock-step: every servo packet advances Webots by one basic time step.

ArduCopter BiCopter frame (FRAME_CLASS 10, see docker/talos.parm):
  SERVO1 = ThrottleLeft (73)   -> motor_left        SERVO3 = TiltMotorLeft (75)  -> tilt_left
  SERVO2 = ThrottleRight (74)  -> motor_right       SERVO4 = TiltMotorRight (76) -> tilt_right
Throttle is linearised (w = sqrt(u) * W_MAX, so thrust ~ u, matching MOT_THST_EXPO 0); the props
counter-rotate with the spin signs of the generated model. Tilt servo 0.5 = vertical (hover), +-TILT_THROW rad.

controllerArgs: --instance N, --sitl-address IP, --camera-port P (grey camera stream like the RoboGames
bridge: TCP, header "=HH" width/height then width*height bytes), --tilt-throw RAD.
"""
import argparse
import math
import os
import select
import socket
import struct
import sys
import threading
import time

try:
    import numpy as np          # not available in the snap's bundled Python
except ImportError:
    np = None

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "talos_hover"))
from controller import Robot  # noqa: E402
from talos_params import SPIN_LEFT, W_MAX  # noqa: E402

FDM_FMT = "d" * 16
CTRL_FMT = "f" * 16
CTRL_SIZE = struct.calcsize(CTRL_FMT)
TILT_HOVER = math.pi / 2


def args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--instance", type=int, default=0)
    ap.add_argument("--sitl-address", default="127.0.0.1")
    ap.add_argument("--camera-port", type=int, default=None)
    ap.add_argument("--camera-fps", type=int, default=10)
    ap.add_argument("--tilt-throw", type=float, default=0.5, help="nacelle tilt at full servo deflection (rad)")
    ap.add_argument("--tilt-dir", type=float, default=1.0, help="+1/-1: servo direction (forward tilt for +)")
    return ap.parse_args()


class TalosBridge:
    def __init__(self, a):
        self.a = a
        self.r = Robot()
        self.dt = int(self.r.getBasicTimeStep())
        dev = self.r.getDevice
        self.imu, self.gyro, self.acc, self.gps = dev("imu"), dev("gyro"), dev("accelerometer"), dev("gps")
        for s in (self.imu, self.gyro, self.acc, self.gps):
            s.enable(self.dt)
        self.mot = [dev("motor_left"), dev("motor_right")]
        for m in self.mot:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.tilt = [dev("tilt_left"), dev("tilt_right")]
        for t in self.tilt:
            t.setPosition(TILT_HOVER)
        self.cam = dev("camera")
        self.cam.enable(max(self.dt, 1000 // a.camera_fps))  # also shows the camera overlay in the GUI
        self.frame = None
        self.next_frame = 0.0
        self.lock = threading.Lock()
        if a.camera_port:
            threading.Thread(target=self.camera_server, daemon=True).start()

    # ---- SITL ----------------------------------------------------------------------------------
    def fdm(self):
        g, acc = self.gyro.getValues(), self.acc.getValues()
        rpy, p, v = self.imu.getRollPitchYaw(), self.gps.getValues(), self.gps.getSpeedVector()
        return struct.pack(FDM_FMT, self.r.getTime(),
                           g[0], -g[1], -g[2],
                           acc[0], -acc[1], -acc[2],
                           rpy[0], -rpy[1], -rpy[2],
                           v[0], -v[1], -v[2],
                           p[0], -p[1], -p[2])

    def apply(self, u):
        thr = [min(max(u[0], 0.0), 1.0), min(max(u[1], 0.0), 1.0)]
        self.mot[0].setVelocity(SPIN_LEFT * math.sqrt(thr[0]) * W_MAX)
        self.mot[1].setVelocity(-SPIN_LEFT * math.sqrt(thr[1]) * W_MAX)
        for k, ch in ((0, 2), (1, 3)):
            s = u[ch] if u[ch] >= 0 else 0.5            # -1 = channel unused -> centred
            # forward tilt (towards airplane mode) lowers the joint angle
            self.tilt[k].setPosition(TILT_HOVER - self.a.tilt_dir * (s - 0.5) * 2 * self.a.tilt_throw)

    def run(self):
        port = 9002 + 10 * self.a.instance
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", port))
        print(f"talos_ardupilot: waiting for ArduPilot SITL on udp:{port} (start it with ./start.sh)", flush=True)
        while not select.select([sock], [], [], 0)[0]:
            if self.r.step(self.dt) == -1:
                return
            self.grab()
        print("talos_ardupilot: SITL connected", flush=True)
        last = time.time()
        while True:
            sock.sendto(self.fdm(), (self.a.sitl_address, port + 1))
            if not select.select([sock], [], [], 1.0)[0]:
                if time.time() - last > 5:
                    print("talos_ardupilot: SITL silent - motors stopped, waiting...", flush=True)
                    self.apply([0, 0, 0.5, 0.5] + [-1] * 12)
                    last = time.time()
                if self.r.step(self.dt) == -1:   # keep Webots alive while SITL restarts
                    break
                continue
            data = sock.recv(512)
            while select.select([sock], [], [], 0)[0]:           # use the newest packet only
                data = sock.recv(512)
            if len(data) < CTRL_SIZE:
                continue
            self.apply(struct.unpack(CTRL_FMT, data[:CTRL_SIZE]))
            last = time.time()
            if self.r.step(self.dt) == -1:
                break
            self.grab()
        sock.close()

    # ---- camera stream -------------------------------------------------------------------------
    def grab(self):
        if not self.a.camera_port or self.r.getTime() < self.next_frame:
            return
        self.next_frame = self.r.getTime() + 1.0 / self.a.camera_fps
        img = self.cam.getImage()
        if img:
            w, h = self.cam.getWidth(), self.cam.getHeight()
            if np is not None:   # mean of B, G, R: same as the RoboGames bridge
                grey = np.frombuffer(img, np.uint8).reshape(h, w, 4)[:, :, :3].mean(axis=2).astype(np.uint8).tobytes()
            else:                # green channel: close to luma, and a cheap byte slice
                grey = bytes(img[1::4])
            with self.lock:
                self.frame = (w, h, grey)

    def camera_server(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self.a.camera_port))
        srv.listen(1)
        print(f"talos_ardupilot: camera stream on tcp:{self.a.camera_port}", flush=True)
        while True:
            conn, _ = srv.accept()
            try:
                while True:
                    with self.lock:
                        f = self.frame
                    if f:
                        conn.sendall(struct.pack("=HH", f[0], f[1]) + f[2])
                    time.sleep(1.0 / self.a.camera_fps)
            except OSError:
                pass
            finally:
                conn.close()


if __name__ == "__main__":
    TalosBridge(args()).run()
