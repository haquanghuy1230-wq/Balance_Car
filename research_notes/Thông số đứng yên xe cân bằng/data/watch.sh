#!/bin/sh
# usage: watch.sh [count] - reads pitch + encoder variables over SWD without halting the MCU.
# Addresses are looked up in the current ELF, so it survives rebuilds.
ELF="c:/Fresher_BV/Balance_Car/build/Debug/Balance_Car.elf"
NM="$HOME/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/15.3.1+st.1/bin/arm-none-eabi-nm.exe"
P="$(ls -d "$HOME/AppData/Local/stm32cube/bundles/programmer/"*/bin | tail -1)"
a() { "$NM" "$ELF" | awk -v s="$1" '$3==s{print "0x"$1}'; }
UT=$(a uwTick); PD=$(a pitch_deg); AC=$(a acc_pitch_deg); MC=$(a mpu_read_count); EL=$(a enc_left); ER=$(a enc_right)
for i in $(seq ${1:-5}); do
  "$P/STM32_Programmer_CLI.exe" -c port=SWD mode=HOTPLUG -r32 $UT 4 -r32 $PD 4 -r32 $AC 4 -r32 $MC 4 -r32 $EL 16 -r32 $ER 16 2>&1 \
    | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' '; echo
done | python -c "
import sys,struct
def enc(w):  # encoder_t: htim, sign(i8), last_cnt(u16), delta(i16), pos(i32)
    b=b''.join(struct.pack('<I',int(x,16)) for x in w)
    return struct.unpack('<b',b[4:5])[0], struct.unpack('<H',b[6:8])[0], struct.unpack('<h',b[8:10])[0], struct.unpack('<i',b[12:16])[0]
print(f\"{'t(s)':>7} {'pitch':>7} {'acc':>7} {'mpu#':>6} | {'L pos':>7} {'L d/5ms':>7} {'L cnt':>6} | {'R pos':>7} {'R d/5ms':>7} {'R cnt':>6}\")
for l in sys.stdin:
    w=l.split()
    if len(w)<12: continue
    t=int(w[0],16)/1000; p=struct.unpack('<f',struct.pack('<I',int(w[1],16)))[0]; ac=struct.unpack('<f',struct.pack('<I',int(w[2],16)))[0]; mc=int(w[3],16)
    ls,lc,ld,lp=enc(w[4:8]); rs,rc,rd,rp=enc(w[8:12])
    print(f'{t:7.2f} {p:7.2f} {ac:7.2f} {mc:6d} | {lp:7d} {ld:7d} {lc:6d} | {rp:7d} {rd:7d} {rc:6d}')
"
