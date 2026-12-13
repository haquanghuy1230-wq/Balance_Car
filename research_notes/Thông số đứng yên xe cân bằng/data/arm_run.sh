#!/bin/sh
# usage: arm_run.sh <expected bal_p hex words (16, as printed by -r32 $(a bal_p) 64)> [log_start]
# Arms only if reset_flags shows no power-on reset and bal_p matches exactly; then starts the logger
# (default 1 = record 8 s from arming, 3 = last 8 s of the run).
. "$(dirname "$0")/addr.sh"
LOG=${2:-1}
RF=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a reset_flags) 4 | grep "^0x" | awk '{print $NF}')
BP=$("$P" -c port=SWD mode=HOTPLUG -r32 $(a bal_p) 64 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' ' | xargs)
if [ "$RF" != "14000000" ]; then echo "ABORT: reset_flags=$RF (power-on reset? recalibrate + rewrite params)"; exit 1; fi
if [ "$BP" != "$1" ]; then echo "ABORT: bal_p mismatch"; echo " got:  $BP"; echo " want: $1"; exit 1; fi
"$P" -c port=SWD mode=HOTPLUG -w32 $(a bal_arm) 1 -w32 $(a log_start) $LOG > /dev/null
"$P" -c port=SWD mode=HOTPLUG -r32 $(a bal) 4 -r32 $(a log_mode) 4 | grep "^0x"
