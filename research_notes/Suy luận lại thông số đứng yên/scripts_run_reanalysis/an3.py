import re, sys, numpy as np
D=sys.argv[1]
rre = re.compile(r't=\s*([+-]\d+) ms\s+pitch=\s*([-\d.]+)\s+err=\s*([-\d.]+)\s+duty=\s*([+-]\d+)\s+dL=\s*([+-]\d+) dR=\s*([+-]\d+)\s+sp_off=([+-][\d.]+)\s+(\w)')
# last row (ms) before fall onset / user tip, chosen by eye from the 50 ms rows
END={33:-715,34:-290,36:-350,37:-150,38:-200,39:-250,40:-450,41:-550}
for r,e in END.items():
    R=[[float(x) for x in m.groups()[:7]] for m in (rre.search(l) for l in open(f'{D}/run{r}.txt')) if m and m.group(8)=='A']
    R=np.array([x for x in R if x[0]<=e]); t=R[:,0]/1000; p=R[:,1]; d=R[:,3]; so=R[:,6]; v=(R[:,4]+R[:,5])/2/0.005
    best=None
    for T in np.arange(0.20,0.70,0.005):
        X=np.c_[np.ones_like(t),np.sin(2*np.pi*t/T),np.cos(2*np.pi*t/T)]
        c,res,*_=np.linalg.lstsq(X,p,rcond=None); s=np.sum((p-X@c)**2)
        if best is None or s<best[0]: best=(s,T,np.hypot(c[1],c[2]),1-s/np.sum((p-p.mean())**2))
    pos=np.sum(R[:,4]+R[:,5])/2
    print(f'run{r} rows {t[0]*1000:+.0f}..{e:+d} n={len(p)}: mean pitch {p.mean():.2f} (sd {p.std():.2f})  sine fit T={best[1]:.3f}s amp {best[2]:.2f} deg R2={best[3]:.2f}  mean duty {d.mean():+.0f}  mean sp_off {so.mean():+.2f}  row-speed sd {v.std():.0f}')
