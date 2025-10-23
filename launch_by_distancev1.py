# launch_by_distance_ascii.py  -- CITRON ESP32 (D27 PWM, D14 LOW)
from machine import Pin, PWM
from time import sleep
import ujson, math

PWM_PIN = 27
LOW_PIN = 14

motor = PWM(Pin(PWM_PIN), freq=1000)
lo    = Pin(LOW_PIN, Pin.OUT); lo.value(0)
USE_U16 = hasattr(motor, "duty_u16")

def set_pwm(p):
    p = max(0, min(1023, int(p)))
    if USE_U16: motor.duty_u16(p * 64)
    else:       motor.duty(p)

def stop():
    set_pwm(0); lo.value(0)

def load_cal():
    with open('cal_pwm.json') as f:
        c = ujson.load(f)
    return c['b0'], c['b1'], c['b2'], c['pmin'], c['pmax']

def solve_pwm(D, b0,b1,b2, pmin,pmax):
    A=b2; B=b1; C=b0-D
    if abs(A) < 1e-12:
        if abs(B) < 1e-12: return max(pmin, min(pmax, (pmin+pmax)/2))
        return max(pmin, min(pmax, -C/B))
    disc = B*B - 4*A*C
    if disc < 0:
        dmin = b0 + b1*pmin + b2*pmin*pmin
        return pmin if D < dmin else pmax
    r = math.sqrt(disc)
    p1 = (-B + r)/(2*A); p2 = (-B - r)/(2*A)
    cand = [p for p in (p1,p2) if pmin <= p <= pmax]
    if not cand:
        mid = 0.5*(pmin+pmax)
        p = p1 if abs(p1-mid) < abs(p2-mid) else p2
        return max(pmin, min(pmax, p))
    mid = 0.5*(pmin+pmax)
    return min(cand, key=lambda p: abs(p-mid))

try:
    b0,b1,b2,pmin,pmax = load_cal()
    print("Loaded cal: p-range [%d..%d]" % (pmin,pmax))
    while True:
        s = input("Target distance (m), or q: ").strip().lower()
        if not s or s.startswith('q'):
            break
        try:
            D = float(s)
        except:
            print("Enter a number like 1.8")
            continue

        p = solve_pwm(D, b0,b1,b2, pmin,pmax)
        print("Using PWM = %.1f" % p)
        input("Press Enter to spin...")
        set_pwm(p)
        sleep(0.7)          # settle
        print("Feed now (5 s)")
        sleep(5)
        stop()
        print("Done.")
        sleep(0.3)
finally:
    stop()
    print("Stopped.")