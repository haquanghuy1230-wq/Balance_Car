from wip import *
p=params()
print("PD + kff scan (kp150 kd12), with accel contamination:")
for kff in (0,0.4,0.6,0.8,1.0,1.2):
    print(f" kff={kff}:",show(closed(p,150,12,kff=kff)))
cnt_per_rad=2050/(2*np.pi)
def lqr(p,thmax,thdmax,xmax,vmax,dmax):
    A,B=plant4(p); r=p['r']
    Q=np.diag([ (r/xmax)**2, 1/thmax**2, (r/vmax)**2, 1/thdmax**2 ])
    R=np.array([[1/dmax**2]])
    P=sl.solve_continuous_are(A,B,Q,R); K=(np.linalg.inv(R)@B.T@P)[0]
    Kphi,Kth,Kphid,Kthd=K
    kp_r=-(Kth+Kphi); kd_r=-(Kthd+Kphid)
    ki_rad=-Kphi/kp_r; kv_rad=-Kphid/kp_r
    kp=kp_r*3600*D2R; kd=kd_r*3600*D2R
    ki=ki_rad/D2R/cnt_per_rad; kv=kv_rad/D2R/cnt_per_rad   # deg per count, deg per (count/s)
    ev=np.linalg.eigvals(A-B@K[None,:])
    return K,kp,kd,ki,kv,ev
for args in [(2*D2R,30*D2R,0.05,0.2,0.3),(2*D2R,30*D2R,0.10,0.3,0.3),(1*D2R,20*D2R,0.03,0.1,0.3),(3*D2R,50*D2R,0.2,0.5,0.3)]:
    K,kp,kd,ki,kv,ev=lqr(p,*args)
    print("\nBryson",[round(a,3) for a in args])
    print(" K[phi,th,phid,thd] (duty frac per rad, rad/s) =",np.round(K,4))
    print(f" cascade: kp={kp:.0f} duty/deg kd={kd:.1f} duty/(deg/s) ki={ki:.5f} deg/count kv={kv:.5f} deg/(count/s)  ratio kv/ki={kv/ki:.2f}s")
    print(" ideal-sensor poles:",show(ev))
    print(" with CF/25Hz/100ms speed LPF/accel:",show(closed(p,kp,kd,kv=kv,ki=ki)))
