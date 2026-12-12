import re, sys, statistics as st
import numpy as np
D = sys.argv[1]
P = {31:(3.2,150,12,0,100),32:(2.4,150,12,0,100),33:(2.4,150,12,.003,100),34:(1.9,150,12,.003,100),
     35:(1.9,200,12,.003,100),36:(1.9,200,12,.006,100),37:(1.9,200,12,.008,100),38:(1.9,200,12,.007,100),
     39:(1.9,200,14,.007,100),40:(1.9,200,14,.0053,100),41:(1.9,200,14,.0053,50)}
wre = re.compile(r'^\s*([+-]\d+)\.\.\s*([+-]\d+)\s+([\d.]+)\s+([+-]\d+)\.\.\s*([+-]\d+)\s+(\d+)\s+([+-]\d+)\s+([+-]\d+)\s+([+-][\d.]+)\.\.([+-][\d.]+)\s+([+-]\d+)')
rre = re.compile(r't=\s*([+-]\d+) ms\s+pitch=\s*([-\d.]+)\s+err=\s*([-\d.]+)\s+duty=\s*([+-]\d+)\s+dL=\s*([+-]\d+) dR=\s*([+-]\d+)\s+sp_off=([+-][\d.]+)\s+(\w)')
pts=[]; allres=[]; agree=tot=0
for r,(sp,kp,kd,kv,db) in P.items():
    W=[];R=[]
    for ln in open(f'{D}/run{r}.txt'):
        m=wre.match(ln)
        if m: W.append([float(x) for x in m.groups()]); continue
        m=rre.search(ln)
        if m and m.group(8)=='A': R.append([float(x) for x in m.groups()[:7]])
    for w in W[:-1]:
        v=(w[6]+w[7])/2
        if w[5]==0 and abs(v)>=80 and max(abs(w[3]),abs(w[4]))<2160 and (w[4]-w[3])<=600:
            pts.append((r,v,(w[3]+w[4])/2))
    rows=[]
    for x in R:
        if abs(x[2])>3.5 or abs(x[3])>=2160: break
        rows.append(x)
    # controller check: residual = duty - kp*(pitch-sp-sp_off) - sgn*db  vs central-diff rate
    res=[];rate=[]
    for i in range(1,len(rows)-1):
        t,p,e,d,dl,dr,so=rows[i]
        if d==0: continue
        res.append(d - kp*(p-sp-so) - (db if d>0 else -db))
        rate.append((rows[i+1][1]-rows[i-1][1])/0.1)
    if len(res)>5:
        k=np.polyfit(rate,res,1); c=np.corrcoef(rate,res)[0,1]
        print(f'run{r}: residual vs rate slope {k[0]:.1f} (kd {kd}) offset {k[1]:+.0f} corr {c:.2f} n={len(res)}')
    for i in range(1,len(rows)):
        dp=rows[i][1]-rows[i-1][1]
        if abs(dp)>=0.5 and rows[i-1][3]!=0:
            tot+=1; agree+= (dp>0)==(rows[i-1][3]<0)
print(f'pitch jumps >=0.5deg/50ms opposite in sign to the preceding duty: {agree}/{tot}')
v=np.array([p[1] for p in pts]); d=np.array([p[2] for p in pts])
A=np.c_[np.sign(v),v]; (d0,c),*_=np.linalg.lstsq(A,d,rcond=None)
print(f'steady windows n={len(pts)}: duty = {d0:.0f}*sgn(v) + {c:.3f}*v ; resid sd {np.std(d-A@[d0,c]):.0f}')
for lo,hi in ((80,400),(400,2000)):
    m=(abs(v)>=lo)&(abs(v)<hi); print(f'  |v| {lo}-{hi}: n={m.sum()} mean |duty|/|v| {np.mean(abs(d[m])/abs(v[m])):.2f}')
m=abs(v)>=300; A2=np.c_[np.sign(v[m]),v[m]]; (d0b,cb),*_=np.linalg.lstsq(A2,d[m],rcond=None); print(f'  |v|>=300 only: duty = {d0b:.0f}*sgn + {cb:.3f}*v  n={m.sum()}')
print(sorted((int(a),int(b),int(c_)) for a,b,c_ in pts))
