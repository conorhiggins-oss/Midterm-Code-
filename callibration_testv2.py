# PWM→Distance calibrator (averages 3 shots per PWM, 5 s spin window)
# CITRON ESP32: D27 = PWM, D14 = LOW (one-direction)
from machine import Pin, PWM
from time import sleep, sleep_ms
import ujson, math

PWM_PIN = 12  # D27 = PWM
LOW_PIN = 13   # D14 = LOW

motor = PWM(Pin(PWM_PIN), freq=1000)
lo    = Pin(LOW_PIN, Pin.OUT); lo.value(0)
USE_U16 = hasattr(motor, "duty_u16")

def set_pwm(p):
    p = max(0, min(1023, int(p)))
    if USE_U16: motor.duty_u16(p*64)
    else:       motor.duty(p)

def stop():
    set_pwm(0); lo.value(0)

def fit_quadratic(xs, ys):
    # Least squares for D = b0 + b1*x + b2*x^2
    s0=s1=s2=s3=s4=0.0; t0=t1=t2=0.0
    for x,y in zip(xs,ys):
        x2=x*x
        s0+=1; s1+=x; s2+=x2; s3+=x2*x; s4+=x2*x2
        t0+=y; t1+=y*x; t2+=y*x2
    A=[[s0,s1,s2],[s1,s2,s3],[s2,s3,s4]]
    T=[t0,t1,t2]
    def det3(m):
        return (m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1])
               -m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0])
               +m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0]))
    def repl(M,c,v):
        R=[row[:] for row in M]
        for i in range(3): R[i][c]=v[i]
        return R
    D0=det3(A)
    if abs(D0)<1e-12:
        n=len(xs); xb=sum(xs)/n; yb=sum(ys)/n
        den=sum((x-xb)**2 for x in xs) or 1.0
        b1=sum((x-xb)*(y-yb) for x,y in zip(xs,ys))/den
        b0=yb-b1*xb
        return b0,b1,0.0
    b0=det3(repl(A,0,T))/D0
    b1=det3(repl(A,1,T))/D0
    b2=det3(repl(A,2,T))/D0
    return b0,b1,b2

def save_cal(b0,b1,b2,pmin,pmax):
    with open('cal_pwm.json','w') as f:
        ujson.dump({'b0':b0,'b1':b1,'b2':b2,'pmin':pmin,'pmax':pmax}, f)

def main():
    print("\n=== PWM Calibration (3 shots avg, 5 s window) ===")
    print("Keep power, gap, angle, and ball type constant.\n")

    # Enter PWM list (comma-separated), e.g.: 380,420,460,500,540,580,620,660,700
    s = input("Enter PWM setpoints (0..1023, comma-separated): ").strip()
    pwm_points = [int(x) for x in s.replace(' ','').split(',') if x != '']
    pwm_points = [max(0,min(1023,p)) for p in pwm_points]
    pwm_points.sort()
    if len(pwm_points) < 3:
        print("Need at least 3 PWM values."); return

    # Timing
    settle_ms   = 700     # spin-up before first feed
    on_time_s   = 5.0     # motor ON duration per shot (you will feed during this window)
    cool_s      = 0.8
    repeats     = 3       # shots per PWM

    # Warm up
    print("Warming up 3 s at mid PWM...")
    mid = pwm_points[len(pwm_points)//2]
    set_pwm(mid); sleep(3); stop(); sleep(1)

    averaged_distances=[]
    try:
        for p in pwm_points:
            print("\n--- PWM %d ---" % p)
            shot_ds = []
            for n in range(1, repeats+1):
                input("Shot %d/%d: place ball, press Enter to spin..." % (n,repeats))
                set_pwm(p)
                sleep_ms(settle_ms)
                print("Feed now; motor stays ON for %.1f s..." % on_time_s)
                # Keep motor running for the full window
                sleep(on_time_s)
                stop()
                while True:
                    try:
                        d = float(input("Enter distance (meters): "))
                        break
                    except:
                        print("Please enter a number like 1.75")
                shot_ds.append(d)
                sleep(cool_s)

            avg_d = sum(shot_ds)/len(shot_ds)
            averaged_distances.append(avg_d)
            print("PWM %d -> avg distance %.3f m (from %s)" % (p, avg_d, shot_ds))

    finally:
        stop()

    # Fit Distance = b0 + b1*PWM + b2*PWM^2
    b0,b1,b2 = fit_quadratic(pwm_points, averaged_distances)
    save_cal(b0,b1,b2, pwm_points[0], pwm_points[-1])

    print("\nSaved cal_pwm.json")
    print("Model: D = %.6f + %.6f*PWM + %.9f*PWM^2" % (b0,b1,b2))
    print("Range: [%d .. %d]" % (pwm_points[0], pwm_points[-1]))

try:
    main()
finally:
    stop()