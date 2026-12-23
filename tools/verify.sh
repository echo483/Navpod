#!/usr/bin/env bash
# Offline regression gate. No serial access, simulator, or flashing.
set -euo pipefail
cd "$(dirname "$0")/.."
python=${NAVPOD_MONITOR_PYTHON:-"$PWD/.venv/bin/python"}
"$python" -c 'import pymavlink, serial'
for mode in Debug Release; do
    dir="build/verify-$mode"
    sanitizers=OFF
    if [[ $mode == Debug ]]; then sanitizers=ON; fi
    cmake -S . -B "$dir" -G Ninja -DCMAKE_BUILD_TYPE="$mode" \
        -DNAVPOD_ENABLE_SANITIZERS="$sanitizers" -DNAVPOD_MONITOR_PYTHON="$python"
    cmake --build "$dir" --parallel 4
    ctest --test-dir "$dir" -N > "$dir/tests.txt"
    grep -q ': sensor_wire$' "$dir/tests.txt"
    grep -q ': hil_replay$' "$dir/tests.txt"
    ctest --test-dir "$dir" --output-on-failure
 done

arm="$PWD/build/verify-arm"
make -C firmware/stm32h753 BUILD="$arm" 'CXX=arm-none-eabi-g++ -fstack-usage' all
elf="$arm/navpod_h753.elf"
arm-none-eabi-nm -CS "$elf" > "$arm/symbols.txt"
awk '
  / (malloc|free|calloc|realloc|_malloc_r|_free_r|_calloc_r|_realloc_r)(@|$)|operator (new|delete)/ {print; bad=1}
  /::g_spi_(rx|tx)_dma$/ {if ($1 !~ /^300000(00|20)$/ || $2 != "00000020") bad=1; dma[$1]=1}
  END {exit (bad || length(dma)!=2)}' "$arm/symbols.txt"
arm-none-eabi-objdump -h "$elf" > "$arm/sections.txt"
awk '$2==".dma_buffer" && $4=="30000000" && $7=="2**5" {ok=1} END {exit !ok}' "$arm/sections.txt"
sha256sum "$arm/navpod_h753.bin"
printf 'PASS: host tests, recorded hardware replay, ARM allocator-symbol and DMA layout checks\n'
