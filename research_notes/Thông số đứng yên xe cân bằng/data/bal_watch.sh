#!/bin/sh
# usage: bal_watch.sh [count] - balance state, pitch, duty, PWM registers
. "$(dirname "$0")/addr.sh"
PD=$(a pitch_deg); BA=$(a bal_arm); BL=$(a bal); BP=$(a bal_p)
for i in $(seq ${1:-3}); do
  "$P" -c port=SWD mode=HOTPLUG -r32 $PD 4 -r32 $BA 4 -r32 $BL 16 -r32 $BP 40 -r32 0x40000034 8 -r32 0x4000083C 8 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' '; echo
done | python -c "
import sys,struct
f=lambda v: struct.unpack('<f',struct.pack('<I',v))[0]; s=lambda v: struct.unpack('<i',struct.pack('<I',v))[0]
for l in sys.stdin:
    w=[int(x,16) for x in l.split()]
    if len(w)<20: continue
    pitch,arm,st,err,duty,stc=f(w[0]),w[1],w[2],f(w[3]),s(w[4]),w[5]; kp,kd,sp,aw,tr,lim,db=f(w[6]),f(w[7]),f(w[8]),f(w[9]),f(w[10]),s(w[11]),s(w[12]); w=w[:11]+w[16:]
    print(f'pitch={pitch:6.2f} err={err:6.2f} arm={arm} {[\"DISARMED\",\"ARMED\",\"TRIPPED\"][st]:8s} duty={duty:+5d} stall={stc} | kp={kp:g} kd={kd:g} sp={sp:.1f} trip={tr:g} lim={lim} db={db} | L CCR1/2={w[11]}/{w[12]} R CCR3/4={w[13]}/{w[14]}')
"
