# PS5 履帶消防車｜微算機期末專題・第 18 組

**LINK 30/55/80**　DualSense 經藍牙連到 ESP32，由 PIC18F4520 控制雙履帶、雲台、警示燈、語音和水泵。

> **暫停通電試車**　八顆 AA 主電池盒接頭曾熔損，原因待查。舊供電圖僅供比對。完成電源檢查並更換受損件前，請勿接電池、USB 或燒錄器。可先執行離線測試。

### 報告與操作

- [兩頁進度報告 PDF](ps5-firetruck-18/docs/progress.pdf) · [可編輯的報告](ps5-firetruck-18/docs/progress.md) · [早期試車紀錄 CSV](ps5-firetruck-18/docs/data/drive-2026-12-16.csv)
- [手把按鍵與燈號](ps5-firetruck-18/docs/controls.md) · [實作與接線索引](ps5-firetruck-18/README.md) · [自動尋火流程](ps5-firetruck-18/docs/AUTO_FIRE_SEARCH.md)
- [底板、履帶和齒輪箱 3MF](ps5-firetruck-18/mechanical/README.md) · [腳位與通訊協定](ps5-firetruck-18/AGENTS.md)

### 程式與驗證

- [PIC 主控](ps5-firetruck-18/ps5_lab.X/main.c) · [ESP32 手把與 NFC](ps5-firetruck-18/esp32/my_platform.c) · [行車與尋火監看](ps5-firetruck-18/tools/monitor)
- [版本、編譯與 HEX](ps5-firetruck-18/firmware/README.md) · [七組離線測試](ps5-firetruck-18/tools/check.sh)

自動尋火預設 `AUTO_DRY_RUN=1`，只模擬該模式的履帶與噴水。雲台會轉動，手動與短按巡邏仍可實際啟泵。手動同向行駛的三檔上限為 30%、55%、80%。連線診斷分辨 `UART LOST` 和 `BT LOST`。

根目錄的 `開啟消防車工具.command` 指向原開發機的另一個目錄。請從這份儲存庫的 `ps5-firetruck-18/` 執行測試與編譯。
