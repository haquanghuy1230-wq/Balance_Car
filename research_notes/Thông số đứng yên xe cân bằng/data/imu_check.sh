#!/bin/sh
# usage: imu_check.sh [n] : car lying still. MPU6050 health (read count vs tick, status) and n raw samples:
# noise, spikes, frozen frames, |a|, temperature, gyro offset vs the boot calibration.
. "$(dirname "$0")/addr.sh"
N=${1:-40}
H() { "$P" -c port=SWD mode=HOTPLUG -r32 $(a mpu_read_count) 4 -r32 $(a uwTick) 4 -r8 $(a mpu_id) 1 -r8 $(a mpu_read_status) 1 -r8 $(a mpu_init_status) 1 -r8 $(a mpu_init_tries) 1 | grep "^0x" | awk '{print $NF}' | tr '\n' ' '; }
H1=$(H)
for i in $(seq $N); do "$P" -c port=SWD mode=HOTPLUG -r8 $(a imu) 14 -r32 $(a acc_pitch_deg) 4 -r32 $(a pitch_deg) 4 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' '; echo; done > "$TEMP/imu_samples.txt"
H2=$(H)
BIAS=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a gyro_bias) 12 | grep "^0x" | sed 's/^0x[0-9A-F]* : //')
python - "$H1" "$H2" "$BIAS" "$TEMP/imu_samples.txt" <<'PY'
import sys,struct,statistics as S,math
f=lambda h: struct.unpack('<f',struct.pack('<I',int(h,16)))[0]
h1=sys.argv[1].split(); h2=sys.argv[2].split()
c1,t1,c2,t2=int(h1[0],16),int(h1[1],16),int(h2[0],16),int(h2[1],16)
print(f'mpu_id=0x{h2[2][-2:]} read_status={int(h2[3],16)} init_status={int(h2[4],16)} init_tries={int(h2[5],16)}')
print(f'reads {c2-c1} in {t2-t1} ms -> {1000*(c2-c1)/(t2-t1):.1f} Hz (200 expected; missing reads = I2C errors)')
bias=[f(x) for x in sys.argv[3].split()]
rows=[]
for line in open(sys.argv[4]):
    w=line.split()
    if len(w)<16: continue
    b=bytes(int(x,16) for x in w[:14]); ax,ay,az,tp,gx,gy,gz=struct.unpack('<7h',b)
    rows.append((ax,ay,az,tp,gx,gy,gz,f(w[14]),f(w[15])))
names=['ax','ay','az','temp','gx','gy','gz','acc_pitch','pitch']
for i,n in enumerate(names):
    v=[r[i] for r in rows]; print(f'{n:9s} mean {S.mean(v):10.2f}  std {S.pstdev(v):8.2f}  min {min(v):9.2f}  max {max(v):9.2f}')
g=[math.sqrt(r[0]**2+r[1]**2+r[2]**2)/16384 for r in rows]
print(f'|a| = {S.mean(g):.4f} g (std {S.pstdev(g):.4f})   temp = {S.mean(r[3] for r in rows)/340+36.53:.2f} C')
print(f'gyro offset now - boot bias (deg/s): gx {(S.mean(r[4] for r in rows)-bias[0])/65.5:+.3f}  gy {(S.mean(r[5] for r in rows)-bias[1])/65.5:+.3f}  gz {(S.mean(r[6] for r in rows)-bias[2])/65.5:+.3f}')
frozen=sum(1 for a,b in zip(rows,rows[1:]) if a[:7]==b[:7]); print(f'identical consecutive frames: {frozen} of {len(rows)-1}')
PY
