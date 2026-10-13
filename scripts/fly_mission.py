"""Fly the Talos around the arena with ArduPilot SITL (pymavlink, GUIDED mode).

Takes off from the start pad, visits landing pads (lands on each, waits, takes off again) and returns home.
Positions are the arena pad centres in Webots world coordinates (tools/build_arena.py, scale x3); they are
converted to ArduPilot local NED relative to the start pad (x north = Webots +x, y east = Webots -y).

    .venv/bin/pip install pymavlink
    .venv/bin/python scripts/fly_mission.py [--pads 2 3] [--alt 5] [--connect tcp:127.0.0.1:5760]
"""
import argparse
import math
import time

from pymavlink import mavutil

START = (-9.550, 8.510)                 # landing_pad_stand_1 (start), Webots x/y
PADS = {                                # landing_pad_stand_N centres, Webots x/y (all pad tops at 1.2 m)
    2: (0.574, 4.925), 3: (8.527, 5.003), 4: (-8.873, -0.939), 5: (-3.923, -7.508), 6: (8.467, -7.478),
}


def ned(xy):
    return xy[0] - START[0], -(xy[1] - START[1])


class Talos:
    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url)
        self.m.wait_heartbeat()
        print(f"connected: system {self.m.target_system}")
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    def mode(self, name):
        self.m.set_mode(self.m.mode_mapping()[name])
        while self.m.flightmode != name:
            self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        print("mode", name)

    def arm(self):
        self.m.arducopter_arm()
        self.m.motors_armed_wait()
        print("armed")

    def cmd(self, command, *p):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, command, 0, *p,
                                     *([0] * (7 - len(p))))

    def pos(self):
        msg = self.m.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=2)
        return (msg.x, msg.y, msg.z) if msg else None

    def takeoff(self, alt):
        self.cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        self.wait(lambda p: -p[2] > alt * 0.92, f"takeoff to {alt} m")

    def goto(self, x, y, alt):
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b110111111000, x, y, -alt, 0, 0, 0, 0, 0, 0, 0, 0)
        self.wait(lambda p: math.hypot(p[0] - x, p[1] - y) < 0.3 and abs(-p[2] - alt) < 0.3,
                  f"goto ({x:.1f}, {y:.1f}, {alt:.1f})", resend=lambda: self.goto_send(x, y, alt))

    def goto_send(self, x, y, alt):
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b110111111000, x, y, -alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def land(self):
        self.mode("LAND")
        self.m.recv_match(type="HEARTBEAT", blocking=True)
        while self.m.motors_armed():
            self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        print("landed, disarmed")

    def wait(self, done, what, timeout=60, resend=None):
        print(what)
        t0 = time.time()
        while time.time() - t0 < timeout:
            p = self.pos()
            if p and done(p):
                return
            if resend and int(time.time() - t0) % 2 == 0:
                resend()
        raise TimeoutError(what)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760")
    ap.add_argument("--pads", type=int, nargs="*", default=[2, 3])
    ap.add_argument("--alt", type=float, default=5.0, help="cruise height above the start pad (m)")
    a = ap.parse_args()

    t = Talos(a.connect)
    for pad in a.pads + [1]:
        target = ned(PADS.get(pad, START))
        t.mode("GUIDED")
        t.arm()
        t.takeoff(a.alt)
        t.goto(*target, a.alt)
        t.land()
        print(f"on pad {pad}")
        time.sleep(3)


if __name__ == "__main__":
    main()
