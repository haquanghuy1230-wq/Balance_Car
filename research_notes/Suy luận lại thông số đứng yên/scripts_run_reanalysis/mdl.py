import numpy as np, wip
from wip import params, plant4, D2R
def closed(p,kp,kd,kv=0,ki=0,kff=0,tau_cf=1.67,fD=25.,tau_v=0.02,h_imu=0.08,comp=False,delay=0.0075):
    A4,B4=plant4(p); r=p['r']; g=p['g']; cnt=2050/(2*np.pi)
    # states: phi,theta,phid,thetad,thf,gf,vf, plus 1st-order Pade-ish lag on duty (x7) for sample+ZOH delay
    n=8; A=np.zeros((n,n)); A[:4,:4]=A4
    Kp=kp/3600/D2R; Kd=kd/3600/D2R
    d=np.zeros(n); d[4]+=Kp; d[5]+=Kd
    d[6]+=Kp*kv*cnt*D2R+kff/3600*cnt
    d[0]+=Kp*ki*cnt*D2R; d[1]-=Kp*ki*cnt*D2R
    if comp: d[5]+=Kp*kv*cnt*D2R  # speed += cnt*gyro  (gyro filtered state used as rate)
    A[:4,7]+=B4[:,0]               # plant driven by delayed duty x7
    A[7,:]+=d/delay; A[7,7]-=1/delay
    phidd=A[2,:].copy(); thdd=A[3,:].copy()
    wc=1/tau_cf; A[4,3]+=1; A[4,4]-=wc; A[4,1]+=wc; A[4,:]-=wc*(r*phidd+h_imu*thdd)/g
    wD=2*np.pi*fD; A[5,3]+=wD; A[5,5]-=wD
    A[6,2]+=1/tau_v; A[6,3]-=1/tau_v; A[6,6]-=1/tau_v
    return np.linalg.eigvals(A)
def osc(ev):
    out=[]
    for z in sorted(ev,key=lambda z:-z.real):
        if z.imag>1e-6 and abs(z.imag)>0.5:
            out.append(f"T={2*np.pi/z.imag:.2f}s z={-z.real/abs(z):+.2f}")
    rr=[f"{z.real:+.2f}" for z in ev if abs(z.imag)<1e-6 and z.real>-3]
    return "; ".join(out[:3])+"  | slow real: "+",".join(rr)
p=params()
cfg=[("r33 kp150 kd12 kv.003",150,12,.003),("r35 kp200 kd12 kv.003",200,12,.003),("r36 kv.006",200,12,.006),
     ("r37 kv.008",200,12,.008),("r38 kv.007",200,12,.007),("r39 kd14 kv.007",200,14,.007),("r40 kd14 kv.0053",200,14,.0053),
     ("PD kp150 kd12",150,12,0)]
for name,kp,kd,kv in cfg: print(f"{name:24s}", osc(closed(p,kp,kd,kv)))
print("--- candidates from r40 (kp200 kd14 kv.0053)")
for name,kw in [("kd18",dict(kd=18)),("kd22",dict(kd=22)),("ki .0003",dict(ki=.0003)),("ki .001",dict(ki=.001)),
                ("comp speed",dict(comp=True)),("tau_v .05",dict(tau_v=.05)),("tau_v .1",dict(tau_v=.1)),("kv .0045",dict(kv=.0045)),
                ("kd18 comp",dict(kd=18,comp=True)),("kd18 ki.0005",dict(kd=18,ki=.0005))]:
    a=dict(kp=200,kd=14,kv=.0053); a.update(kw); print(f"{name:24s}", osc(closed(p,**a)))
