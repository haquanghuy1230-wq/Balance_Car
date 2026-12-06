# sourced: defines a() -> "0xADDR" of a symbol in the current ELF, and P = programmer CLI
ELF="c:/Fresher_BV/Balance_Car/build/Debug/Balance_Car.elf"
NM="$HOME/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/15.3.1+st.1/bin/arm-none-eabi-nm.exe"
P="$HOME/AppData/Local/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI.exe"
a() { "$NM" "$ELF" | awk -v s="$1" '$3==s{print "0x"$1}'; }
