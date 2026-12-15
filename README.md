# PS5 履帶消防車

第 18 組微算機期末專題。PS5 手把透過 ESP32 與 PIC18F4520 控制履帶消防車。

**2026-12-16 試車版**已測通三檔前進、後退與火焰感測噴水。拔除 SG90 後手把連線恢復，電池供電時的雲台分線方案仍待驗證。

- [試車步驟、供電圖與目前進度](ps5-firetruck-18/README.md)
- [PIC 主控程式](ps5-firetruck-18/ps5_lab.X/main.c) · [ESP32 手把與 NFC](ps5-firetruck-18/esp32/my_platform.c)
- [詳細腳位與編譯說明](ps5-firetruck-18/AGENTS.md) · [行車 CSV、測距、斷線監看](ps5-firetruck-18/tools/monitor)

根目錄的 `開啟消防車工具.command` 是原開發機的本機連結，可能指向另一份程式。編譯這個版本時請確認使用本儲存庫下的 `ps5-firetruck-18/` 原始碼。
