#!/bin/sh
# usage: log_read.sh [start|trigger|run]
#   run     : record until the armed run ends (keeps the last 8 s) and exit
#   start   : record 3 s from now, wait, then read
#   trigger : arm the logger (records once |pitch - setpoint| > 6 deg, keeps 200 ms before) and exit
#   (none)  : read and analyse the current log
. "$(dirname "$0")/addr.sh"
if [ "$1" = "trigger" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x2 > /dev/null; echo "logger waiting for a tilt > 6 deg"; exit 0; fi
if [ "$1" = "run" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x3 > /dev/null; echo "logger recording until the armed run ends"; exit 0; fi
if [ "$1" = "start" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x1 > /dev/null; echo "logging 3 s..."; python -c "import time; time.sleep(3.3)"; fi
HDR=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a log_mode) 4 -r32 $(a log_w) 4 -r32 $(a log_trig) 4 -r32 $(a bal_p) 12 | grep "^0x" | awk '{print $NF}' | tr '\n' ' ')
"$P" -c port=SWD mode=HOTPLUG -r8 $(a log_buf) 12800 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | python "$(dirname "$0")/log_analyse.py" $HDR
