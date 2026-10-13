from controller import Robot
r = Robot(); dt = int(r.getBasicTimeStep())
gps = r.getDevice("gps"); gps.enable(dt)
for n in ("motor_left", "motor_right", "tilt_left", "tilt_right"):
    globals()[n] = r.getDevice(n)
for m in (motor_left, motor_right):
    m.setPosition(float("inf"))
import sys
w = float(sys.argv[1]) if len(sys.argv) > 1 else 130.0
sgn = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
tilt_left.setPosition(1.5708); tilt_right.setPosition(1.5708)
t = 0
while r.step(dt) != -1:
    t += dt
    if t > 1000:
        motor_left.setVelocity(sgn * w); motor_right.setVelocity(-sgn * w)
    if t % 500 == 0:
        print(f"t={t/1000:.1f} gps={[round(v,3) for v in gps.getValues()]}", flush=True)
    if t > 5000: break
