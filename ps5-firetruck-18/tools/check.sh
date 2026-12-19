#!/bin/sh
# 在專案目錄執行離線檢查。測試使用模擬標頭及資料，不會開啟序列埠。
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
gcc -std=c99 -ffreestanding -Wall -Wextra -Wno-unknown-pragmas -fsyntax-only -Itools/mock_pic ps5_lab.X/main.c
gcc -std=gnu17 -Wall -Wextra -Werror -Wno-unused-parameter -Wno-sign-compare -fsyntax-only -Itools/mock_esp esp32/my_platform.c
cc -std=c99 -Wall -Wextra -Wno-unknown-pragmas -Itools/mock_pic tools/test_uart_keys.c -o "$tmp/keys"
"$tmp/keys"
for suite in lcd_sensors lcd_ack auto_monitor auto_search link_diag slow_forward; do
    python3 "tools/test_$suite.py"
done
