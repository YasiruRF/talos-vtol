"""Open-loop smoke test: nacelles to hover, rotors to a fixed speed; logs height and tilt.
controllerArgs: [omega_rad_s]"""
import sys
from controller import Robot

r = Robot()
dt = int(r.getBasicTimeStep())
gps = r.getDevice("gps")
gps.enable(dt)
mot = [r.getDevice("motor_left"), r.getDevice("motor_right")]
tilt = [r.getDevice("tilt_left_sensor"), r.getDevice("tilt_right_sensor")]
for s in tilt:
    s.enable(dt)
for m in mot:
    m.setPosition(float("inf"))
    m.setVelocity(0)
for n in ("tilt_left", "tilt_right"):
    r.getDevice(n).setPosition(1.5708)
w = float(sys.argv[1]) if len(sys.argv) > 1 else 130.0
t = 0
while r.step(dt) != -1:
    t += dt
    if t > 1000:
        mot[0].setVelocity(-w)  # left prop is left-handed: -w gives thrust
        mot[1].setVelocity(w)
    if t % 200 < dt:
        print(f"t={t/1000:.2f} z={gps.getValues()[2]:.3f} tilt={tilt[0].getValue():.2f}/{tilt[1].getValue():.2f}", flush=True)
    if t > 4000:
        break
