# Linear WIP model, voltage (duty) driven, estimated params. States:
# [phi, theta, phid, thetad, thf(CF pitch), gf(filtered gyro), vf(filtered wheel speed)]
import numpy as np, scipy.linalg as sl, sys
D2R=np.pi/180
def params(l=0.09, ts=0.35, w0=13.8, Jr=0.0):
    p=dict(M=1.12, mw=0.08, r=0.0325, l=l, Jb=1.12*0.2**2/12, g=9.81, ts=ts, w0=w0, Jr=Jr)
    return p
def mech(p):
    M,mw,r,l,Jb,g=p['M'],p['mw'],p['r'],p['l'],p['Jb'],p['g']
    Jw=0.5*mw*r*r; Jr=2*p['Jr']
    Mm=np.array([[(mw+M)*r*r+Jw+Jr, M*r*l-Jr],[M*r*l-Jr, Jb+M*l*l+Jr]])
    Mi=np.linalg.inv(Mm)
    b=2*p['ts']/p['w0']          # back-EMF damping, both motors, N m s/rad
    Tu=2*p['ts']                 # torque per unit duty, both motors
    # qdd = Mi*( [tau; -tau] + [0; M g l th] ), tau = Tu*d - b*(phid-thd)
    return Mi,b,Tu
def plant4(p):
    Mi,b,Tu=mech(p); M,g,l=p['M'],p['g'],p['l']
    A=np.zeros((4,4)); B=np.zeros((4,1)); A[0,2]=A[1,3]=1
    e=np.array([1,-1])
    A[2:,1]=Mi@np.array([0,M*g*l])
    A[2:,2]=Mi@e*(-b); A[2:,3]=Mi@e*(b)
    B[2:,0]=Mi@e*Tu
    return A,B
def closed(p, kp, kd, kv=0, ki=0, kff=0, tau_cf=0.495, fD=25.0, tau_v=0.1, accel=True, h_imu=0.08, thsp_err=0):
    """kp duty/deg, kd duty/(deg/s), kv deg per (count/s), ki deg per count, kff duty per (count/s)
    duty full scale 3600. Returns closed-loop eigenvalues of 7-state system."""
    A4,B4=plant4(p); r=p['r']; g=p['g']
    cpr=2050; cnt_per_rad=cpr/(2*np.pi)
    Kp=kp/3600/D2R; Kd=kd/3600/D2R          # per rad, per rad/s (duty fraction)
    # setpoint offset (rad) = -(kv*speed_cnt + ki*travel_cnt)*D2R ; speed counts/s = vf*cnt_per_rad
    # NB encoder counts wheel rotation relative to body: phi-theta
    n=7; A=np.zeros((n,n))
    A[:4,:4]=A4
    # control d = Kp*(thf - sp) + Kd*gf + kff/3600*vf*cnt
    # sp = -(kv*vf*cnt + ki*(phi-theta)*cnt)*D2R
    d=np.zeros(n)
    d[4]+=Kp; d[5]+=Kd
    d[6]+=Kp*kv*cnt_per_rad*D2R + kff/3600*cnt_per_rad
    d[0]+=Kp*ki*cnt_per_rad*D2R; d[1]-=Kp*ki*cnt_per_rad*D2R
    A[:4,:]+=np.outer(B4[:,0],d)
    # wheel accel row (phidd) and theta dd rows now known
    phidd=A[2,:]; thdd=A[3,:]
    wc=1/tau_cf
    # CF: thf' = gyro + (th_acc - thf)/tau ; th_acc = th - (r*phidd + h*thdd)/g
    A[4,3]+=1; A[4,4]-=wc; A[4,1]+=wc
    if accel: A[4,:]-=wc*(r*phidd+h_imu*thdd)/g
    wD=2*np.pi*fD; A[5,3]+=wD; A[5,5]-=wD
    # wheel speed filter on relative speed phid-thd
    A[6,2]+=1/tau_v; A[6,3]-=1/tau_v; A[6,6]-=1/tau_v
    return np.linalg.eigvals(A)
def show(ev):
    out=[]
    for z in sorted(ev,key=lambda z:abs(z)):
        if abs(z.imag)>1e-6 and z.imag<0: continue
        s=f"{z.real:8.3f}{z.imag:+8.3f}j"
        if abs(z.imag)>1e-6: s+=f" (T={2*np.pi/abs(z.imag):.2f}s, zeta={-z.real/abs(z):.2f})"
        out.append(s)
    return "; ".join(out)
if __name__=="__main__":
    p=params()
    A,B=plant4(p)
    print("open-loop eig:",show(np.linalg.eigvals(A)))
    for acc in (False,True):
        print(f"PD only kp150 kd12 accelContam={acc}:",show(closed(p,150,12,accel=acc)))
