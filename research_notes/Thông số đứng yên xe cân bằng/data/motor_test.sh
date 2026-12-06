#!/bin/sh
# usage: motor_test.sh <left_duty> <right_duty> <ms>   (duty clamped in firmware to +-720 = 20 %)
ELF="c:/Fresher_BV/Balance_Car/build/Debug/Balance_Car.elf"
NM="$HOME/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/15.3.1+st.1/bin/arm-none-eabi-nm.exe"
P="$(ls -d "$HOME/AppData/Local/stm32cube/bundles/programmer/"*/bin | tail -1)/STM32_Programmer_CLI.exe"
a() { "$NM" "$ELF" | awk -v s="$1" '$3==s{print "0x"$1}'; }
hex() { printf '0x%08X' $(( $1 & 0xFFFFFFFF )); }
EL=$(a enc_left); ER=$(a enc_right); TL=$(a test_left); TR=$(a test_right); TM=$(a test_ms)
pos() { "$P" -c port=SWD mode=HOTPLUG -r32 $(printf '0x%X' $((EL+12))) 4 -r32 $(printf '0x%X' $((ER+12))) 4 2>&1 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' '; }
B=$(pos)
"$P" -c port=SWD mode=HOTPLUG -w32 $TL $(hex $1) -w32 $TR $(hex $2) -w32 $TM $(hex $3) >/dev/null 2>&1
python -c "import time; time.sleep($3/1000+0.3)"
A=$(pos)
CCR=$("$P" -c port=SWD mode=HOTPLUG -r32 0x4000083C 8 -r32 0x40000034 8 -r32 $TM 4 2>&1 | grep "^0x" | sed 's/^0x[0-9A-F]* : //' | tr '\n' ' ')
python -c "
import struct
s=lambda h: struct.unpack('<i',struct.pack('<I',int(h,16)))[0]
b='$B'.split(); a='$A'.split(); c='$CCR'.split()
dl=s(a[0])-s(b[0]); dr=s(a[1])-s(b[1]); t=$3/1000
print(f'cmd L=$1 R=$2 for $3 ms')
print(f'left : {dl:+6d} counts  ({dl/t:+7.0f} counts/s)')
print(f'right: {dr:+6d} counts  ({dr/t:+7.0f} counts/s)')
print(f'after: TIM4 CCR3/4={int(c[0],16)}/{int(c[1],16)}  TIM2 CCR1/2={int(c[2],16)}/{int(c[3],16)}  test_ms={s(c[4])}  (all 0 = stopped)')
"
