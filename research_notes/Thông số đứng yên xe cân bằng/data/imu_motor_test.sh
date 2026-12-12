#!/bin/sh
# usage: imu_motor_test.sh <duty> <ms> : car on a stand, wheels free. Reads pitch / accel-pitch / gyro-integral / rate
# before, while both wheels run at +duty, between, while at -duty, and after.
. "$(dirname "$0")/addr.sh"
D=$1; MS=$2
hex() { printf '0x%08X' $(( $1 & 0xFFFFFFFF )); }
rd() { "$P" -c port=SWD mode=HOTPLUG -r32 $(a pitch_deg) 4 -r32 $(a acc_pitch_deg) 4 -r32 $(a gyro_only_deg) 4 -r32 $(a rate_dps) 4 | grep "^0x" | awk '{print $NF}' | tr '\n' ' ' | xargs python -c "
import struct,sys; f=[struct.unpack('<f',struct.pack('<I',int(h,16)))[0] for h in sys.argv[1:]]
print('$1 pitch=%7.2f acc=%7.2f gyro_int=%7.2f rate=%6.2f' % tuple(f))"; }
run() { "$P" -c port=SWD mode=HOTPLUG -w32 $(a test_left) $(hex $1) -w32 $(a test_right) $(hex $1) -w32 $(a test_ms) $(hex $MS) > /dev/null; }
for i in 1 2 3; do rd idle; done
run $D; for i in 1 2 3 4; do rd "fwd$D"; done
python -c "import time; time.sleep(1.5)"; for i in 1 2 3; do rd idle; done
run -$D; for i in 1 2 3 4; do rd "bwd$D"; done
python -c "import time; time.sleep(1.5)"; for i in 1 2 3; do rd idle; done
