#!/bin/bash
# =====================================================================================
#  check_firmware.sh - Verifica que TODOS los .c del firmware compilen (solo sintaxis)
#  en el PC, usando las cabeceras reales del BSP y de FreeRTOS y un system.h sintetico
#  (fake_bsp/system.h) con los mismos nombres y direcciones que System.qsys.
#  No reemplaza la compilacion con Nios II SBT, pero detecta errores de C antes de ir
#  al laboratorio.          Uso:  ./check_firmware.sh
# =====================================================================================
cd "$(dirname "$0")/.." || exit 1
BSP=ROB3D_bsp; FR=ROB3D/FreeRTOS; FAIL=0
for f in ROB3D/*.c; do
  out=$(gcc -fsyntax-only -std=gnu99 -Wall -Wextra -Wno-unused-parameter -Wno-int-to-pointer-cast \
        -D__nios2__ -DDO_NOT_USE_JTAG_UART -include sim/fake_bsp/nios_builtins.h -Isim/fake_bsp \
        -IROB3D -I$FR -I$FR/Source/include -I$FR/Source/portable/GCC/NiosII \
        -I$BSP/HAL/inc -I$BSP/drivers/inc "$f" 2>&1 | grep -E "error|warning" | grep -v "HAL/inc/\|drivers/inc/")
  if [ -n "$out" ]; then echo "FALLO $f"; echo "$out"; FAIL=1; else echo "OK    $f"; fi
done
exit $FAIL
