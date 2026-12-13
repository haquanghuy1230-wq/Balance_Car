#!/bin/sh
# usage: imu_drift.sh [minutes] : car lying still. Every 30 s: mean of 8 reads of accel pitch, CF pitch, temperature.
. "$(dirname "$0")/addr.sh"
M=${1:-10}; A=$(a acc_pitch_deg); PD=$(a pitch_deg); IM=$(a imu)
T0=$(date +%s)
while [ $(( $(date +%s) - T0 )) -lt $(( M * 60 )) ]; do
  for i in 1 2 3 4 5 6 7 8; do "$P" -c port=SWD mode=HOTPLUG -r32 $A 4 -r32 $PD 4 -r8 $(printf '0x%X' $((IM+6))) 2 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' '; echo; done |
  python -c "
import sys,struct,statistics as S
f=lambda h: struct.unpack('<f',struct.pack('<I',int(h,16)))[0]
r=[l.split() for l in sys.stdin if len(l.split())>=4]
acc=[f(w[0]) for w in r]; p=[f(w[1]) for w in r]; t=[struct.unpack('<h',bytes([int(w[2],16),int(w[3],16)]))[0]/340+36.53 for w in r]
print('t=%4ds acc=%8.3f pitch=%8.3f temp=%6.2f' % ($(date +%s)-$T0, S.mean(acc), S.mean(p), S.mean(t)), flush=True)"
  python -c "import time; time.sleep(25)"
done
