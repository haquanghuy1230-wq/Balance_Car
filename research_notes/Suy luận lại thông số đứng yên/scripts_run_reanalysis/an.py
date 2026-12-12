import re, sys, statistics as st, math
D = sys.argv[1]
P = {31:(3.2,150,12,0,100),32:(2.4,150,12,0,100),33:(2.4,150,12,.003,100),34:(1.9,150,12,.003,100),
     35:(1.9,200,12,.003,100),36:(1.9,200,12,.006,100),37:(1.9,200,12,.008,100),38:(1.9,200,12,.007,100),
     39:(1.9,200,14,.007,100),40:(1.9,200,14,.0053,100),41:(1.9,200,14,.0053,50)}
wre = re.compile(r'^\s*([+-]\d+)\.\.\s*([+-]\d+)\s+([\d.]+)\s+([+-]\d+)\.\.\s*([+-]\d+)\s+(\d+)\s+([+-]\d+)\s+([+-]\d+)\s+([+-][\d.]+)\.\.([+-][\d.]+)\s+([+-]\d+)')
rre = re.compile(r't=\s*([+-]\d+) ms\s+pitch=\s*([-\d.]+)\s+err=\s*([-\d.]+)\s+duty=\s*([+-]\d+)\s+dL=\s*([+-]\d+) dR=\s*([+-]\d+)\s+sp_off=([+-][\d.]+)\s+(\w)')
CPD = 2050/360  # counts per deg of wheel-vs-body rotation
for r,(sp,kp,kd,kv,db) in P.items():
    W=[];R=[]
    for ln in open(f'{D}/run{r}.txt'):
        m=wre.match(ln)
        if m: W.append([float(x) for x in m.groups()]); continue
        m=rre.search(ln)
        if m and m.group(8)=='A': R.append([float(x) for x in m.groups()[:7]])
    print(f'\n=== run{r} sp{sp} kp{kp} kd{kd} kv{kv} db{db}  kp*kv={kp*kv:.2f}  kd_eff={kd-kp*kv*CPD:.1f}')
    # creep windows: 0 flips, |v|>=80, no clamp, not the last window
    for w in W[:-1]:
        t0,t1,me,dmin,dmax,fl,vl,vr,smin,smax,pos=w
        v=(vl+vr)/2
        if fl==0 and abs(v)>=80 and max(abs(dmin),abs(dmax))<2160:
            dm=(dmin+dmax)/2; so=(smin+smax)/2
            sgn=1 if dm>0 else -1
            e0=(dm - sgn*db)/kp + so   # rate ~0 assumed
            print(f'  creep {t0:+6.0f}: v={v:+6.0f} duty_mid={dm:+6.0f} (rng {dmax-dmin:4.0f}) sp_off_mid={so:+.2f} -> pitch~{sp+e0:5.2f}  duty/v={dm/v:.2f}')
    # oscillation rows: before fall (stop at first |err|>3 or duty clamp)
    rows=[]
    for x in R:
        if abs(x[2])>3.5 or abs(x[3])>=2160: break
        rows.append(x)
    if len(rows)<8: print('  rows: too few'); continue
    p=[x[1] for x in rows]; mu=st.mean(p)
    ups=[rows[i][0] for i in range(1,len(rows)) if p[i-1]<mu<=p[i]]
    per=[b-a for a,b in zip(ups,ups[1:])]
    # local maxima of pitch
    pk=[rows[i][0] for i in range(1,len(rows)-1) if p[i]>p[i-1] and p[i]>=p[i+1] and p[i]>mu]
    pkp=[b-a for a,b in zip(pk,pk[1:])]
    # autocorrelation
    n=len(p); c=[sum((p[i]-mu)*(p[i+k]-mu) for i in range(n-k))/(n-k) for k in range(n//2)]
    best=max(range(3,len(c)), key=lambda k:c[k]) if len(c)>3 else 0
    jumps=[(rows[i][0],p[i]-p[i-1],rows[i-1][3]) for i in range(1,len(rows)) if abs(p[i]-p[i-1])>=0.5]
    dutyamp=(max(x[3] for x in rows)-min(x[3] for x in rows))/2
    spamp=(max(x[6] for x in rows)-min(x[6] for x in rows))/2
    print(f'  rows {rows[0][0]:+.0f}..{rows[-1][0]:+.0f} n={n}: pitch mean {mu:.2f} (err {mu-sp:+.2f}) p2p/2 {(max(p)-min(p))/2:.2f}  duty half {dutyamp:.0f}  sp_off half {spamp:.1f} -> kp*sp_off {kp*spamp:.0f}')
    print(f'   up-cross periods {per}  peak-to-peak {pkp}  autocorr peak lag {best*50} ms')
    print(f'   >=0.5 deg/50ms jumps (t, dpitch, duty before): {[(int(a),round(b,2),int(c_)) for a,b,c_ in jumps]}')
    # calm oscillating windows summary (exclude last, creep, clamp)
    cw=[w for w in W[:-1] if w[5]>=1 and max(abs(w[3]),abs(w[4]))<2160]
    if cw: print(f'   osc windows n={len(cw)}: median max|err| {st.median([w[2] for w in cw]):.2f}  median flips {st.median([w[5] for w in cw])}  median duty half {st.median([(w[4]-w[3])/2 for w in cw]):.0f}  median sp_off half {st.median([(w[9]-w[8])/2 for w in cw]):.2f}')
