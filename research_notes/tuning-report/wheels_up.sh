#!/bin/sh
# usage: wheels_up.sh <duty> <name>   wheels lifted, bal_arm must be 0
# Logs 5 s, runs both wheels forward at <duty> for 1.5 s, then prints the max wheel speed.
D="$(dirname "$0")/../Thông số đứng yên xe cân bằng/data"
. "$D/addr.sh"
ARM=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a bal_arm) 4 | grep "^0x" | awk '{print $NF}')
[ "$ARM" = "00000000" ] || { echo "abort: bal_arm=$ARM, write 0 first"; exit 1; }
H=$(printf '0x%08X' $1)
"$P" -c port=SWD mode=HOTPLUG -w32 $(a test_left) $H -w32 $(a test_right) $H > /dev/null
RB=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a test_left) 8 | grep "^0x" | sed 's/^0x[0-9A-F]* : //')
[ "$RB" = "$(printf '%08X %08X' $1 $1)" ] || { echo "abort: test_left/right read back '$RB'"; exit 1; }
"$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x00000001 > /dev/null
"$P" -c port=SWD mode=HOTPLUG -w32 $(a test_ms) 0x000005DC > /dev/null   # 1500 ms
python -c "import time; time.sleep(5.3)"
sh "$D/log_read.sh" read "$2" > /dev/null
python "$(dirname "$0")/wheels_up.py" "$2.hex"
