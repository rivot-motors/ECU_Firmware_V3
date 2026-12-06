$cli = "C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107\tools\bin\STM32_Programmer_CLI.exe"
$elf = "e:\Development\company\RIVOT\Projects\RIVOT_ECU_FIRMWARE\ECU_Firmware_v3.0\Debug\ECU_Firmware_v3.0.elf"

Write-Host "Connecting to ST-Link and flashing ECU Firmware..." -ForegroundColor Cyan
& $cli -c port=SWD freq=4000 -w $elf -v -rst

