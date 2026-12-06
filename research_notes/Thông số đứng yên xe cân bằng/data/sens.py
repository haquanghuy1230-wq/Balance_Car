from wip import *
import lqr as L
for Jr in (0,2.5e-4,5e-4,1e-3):
    p=params(Jr=Jr)
    print(f"Jr={Jr}: PD150/12:",show(closed(p,150,12)))
    K,kp,kd,ki,kv,ev=L.lqr(p,2*D2R,30*D2R,0.10,0.3,0.3)
    print(f"   LQR-B kp={kp:.0f} kd={kd:.1f} ki={ki:.5f} kv={kv:.5f}  real:",show(closed(p,kp,kd,kv=kv,ki=ki)))
    print("   same + CF tau 1.5 + speed LPF 20ms:",show(closed(p,kp,kd,kv=kv,ki=ki,tau_cf=1.5,tau_v=0.02)))
print("\nLQR with heavier duty penalty (smaller gains), Jr=2.5e-4:")
p=params(Jr=2.5e-4)
for dmax in (0.1,0.05,0.03):
    K,kp,kd,ki,kv,ev=L.lqr(p,5*D2R,60*D2R,0.3,0.5,dmax)
    print(f" dmax={dmax}: kp={kp:.0f} kd={kd:.1f} kd/kp={kd/kp:.3f}s ki={ki:.5f} kv={kv:.5f} kv/ki={kv/ki:.2f}s | ideal:",show(ev))
    print("    real sensors:",show(closed(p,kp,kd,kv=kv,ki=ki)))
    print("    CF1.5,v20ms :",show(closed(p,kp,kd,kv=kv,ki=ki,tau_cf=1.5,tau_v=0.02)))
