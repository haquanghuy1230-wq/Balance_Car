# Compares runs 54-65 (python compare_runs54_65.py); reuses load_hex/period from ../../Cấu hình tốt nhất và bộ lọc/run_review.py
import os, numpy as np
d=r"C:/Fresher_BV/Balance_Car/research_notes/Cấu hình tốt nhất và bộ lọc"
exec(open(os.path.join(d,'run_review.py'),encoding='utf-8').read().split("\ndef hex_metrics")[0]); D=os.path.join(d,"..","Thông số đứng yên xe cân bằng","data")
for n,a,b in [('54',1,8),('55',1,5.5),('56',1,8),('57',1,8),('58',1,8),('59',1,8),('60',1,8),('61b',1,8),('62',1,8),('63',1,8),('64',1,8),('65',1,8)]:
    g=load_hex(n); t=g['t']; m=(t>=a)&(t<b); p=g['p'][m]; pos=np.cumsum((g['dl']+g['dr'])/2)
    flips=np.sum(np.diff(np.sign(g['d'][m]))!=0)/(b-a)
    q=p-p.mean(); f=np.fft.rfftfreq(len(q),.005); P_=np.abs(np.fft.rfft(q*np.hanning(len(q))))**2
    print(n,'%g-%gs: mean %.2f sd %.2f p2p %.2f |duty| %.0f dutymax %.0f flips/s %.1f period %.2f 6-10Hz %.0f%% | pos min %.0f max %.0f final %.0f so %.2f' % (a,b,p.mean(),p.std(),np.ptp(p),np.abs(g['d'][m]).mean(),np.abs(g['d'][m]).max(),flips,period(p),100*P_[(f>6)&(f<10)].sum()/P_[f>.5].sum(),pos.min(),pos.max(),pos[-1],g['so'][m].mean()))
from numpy.fft import rfft, irfft, rfftfreq
for n,a,b in [('54',1,8),('55',1,5.5),('56',1,8),('57',1,8),('58',1,8),('59',1,8),('60',1,8),('61b',1,8),('62',1,8),('63',1,8),('64',1,8),('65',1,8)]:
    g=load_hex(n); t=g['t']; p=g['p'][(t>=a)&(t<b)]; q=p-p.mean(); F=rfft(q); f=rfftfreq(len(q),.005)
    hi=irfft(np.where((f>6)&(f<10),F,0),len(q)); lo=irfft(np.where((f>1.5)&(f<5),F,0),len(q))
    print(n,'sd band 6-10Hz %.3f  1.5-5Hz %.3f' % (hi.std(), lo.std()))
