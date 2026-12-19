#!/bin/sh
# usage: log_read.sh [start|trigger|run|read NAME]
#   run     : record until the armed run ends (keeps the last 5 s) and exit
#   start   : record 3 s from now, wait, then read
#   trigger : arm the logger (records once |pitch - setpoint| > 6 deg, keeps 200 ms before) and exit
#   read NAME (or none, NAME = log): read the 16-byte log -> NAME_raw.hex (ring order),
#             NAME.hex (chronological + header), NAME.png, summary (../../tuning-report/log16.py)
. "$(dirname "$0")/addr.sh"
if [ "$1" = "trigger" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x2 > /dev/null; echo "logger waiting for a tilt > 6 deg"; exit 0; fi
if [ "$1" = "run" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x3 > /dev/null; echo "logger recording until the armed run ends"; exit 0; fi
if [ "$1" = "start" ]; then "$P" -c port=SWD mode=HOTPLUG -w32 $(a log_start) 0x1 > /dev/null; echo "logging 3 s..."; python -c "import time; time.sleep(3.3)"; fi
NAME=${2:-log}
MODE=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a log_mode) 4 | grep "^0x" | awk '{print $NF}')
[ "$MODE" = "00000000" ] || echo "warning: log_mode=$MODE, logger still recording"
# log_w, log_trig, then bal_p as 17 words (one -r32 per item keeps one value per output word)
HDR=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a log_w) 4 -r32 $(a log_trig) 4 -r32 $(a bal_p) 68 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' ')
"$P" -c port=SWD mode=HOTPLUG -r8 $(a log_buf) 16000 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' > "${NAME}_raw.hex"
python "$(dirname "$0")/../../tuning-report/log16.py" "${NAME}_raw.hex" $HDR --out "$NAME"
