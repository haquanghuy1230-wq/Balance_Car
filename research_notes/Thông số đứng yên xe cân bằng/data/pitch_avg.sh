#!/bin/sh
# usage: pitch_avg.sh [n] : read pitch_deg n times over SWD, print each and the mean/min/max
. "$(dirname "$0")/addr.sh"
N=${1:-15}; A=$(a pitch_deg)
for i in $(seq $N); do "$P" -c port=SWD mode=HOTPLUG -r32 $A 4 | grep "^0x" | awk '{print $NF}'; done |
python -c "
import sys, struct
v = [struct.unpack('<f', struct.pack('<I', int(x, 16)))[0] for x in sys.stdin.read().split()]
print(' '.join(f'{x:.2f}' for x in v)); print(f'mean {sum(v)/len(v):.2f}  min {min(v):.2f}  max {max(v):.2f}  (n={len(v)})')"
