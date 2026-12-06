from wip import *
p=params()
kp,kd,ki,kv=755,80.7,0.00142,0.00295
print("LQR set B diagnosis (slow-mode):")
for lab,kw in [("baseline",{}),("no accel contam",dict(accel=False)),("CF tau 0.2",dict(tau_cf=0.2)),("CF tau 1.0",dict(tau_cf=1.0)),
               ("CF tau 2.0",dict(tau_cf=2.0)),("speed LPF 20ms",dict(tau_v=0.02)),("speed LPF 300ms",dict(tau_v=0.3)),("D filter 10Hz",dict(fD=10)),
               ("no accel, CF 0.5",dict(accel=False,tau_cf=0.5)),("h_imu=0",dict(h_imu=0))]:
    print(f" {lab:20s}",show(closed(p,kp,kd,kv=kv,ki=ki,**kw)))
print("\nUser PD kp150 kd12 + cascade scan (deg/count, deg/(count/s)):")
for ki in (0,0.0005,0.001,0.002):
    for kv in (0,0.002,0.005,0.01,0.02):
        ev=closed(p,150,12,kv=kv,ki=ki)
        print(f" ki={ki:<7} kv={kv:<6} maxRe={max(ev.real):6.2f} |",show(ev))
