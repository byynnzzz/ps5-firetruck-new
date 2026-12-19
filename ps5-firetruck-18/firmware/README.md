# LINK 30/55/80 編譯紀錄

[下載 PIC18F4520 程式 HEX](PIC18F4520-LINK-30-55-80.hex) · [主程式](../ps5_lab.X/main.c) · [測試腳本](../tools/check.sh)

主電池盒接頭曾熔損，目前只做離線驗證。此檔為 XC8 編譯結果，未加入個別晶片的 EEPROM 與 ID 備份。保留原晶片資料時，更新前應先獨立備份。自動尋火預設為模擬模式，手動駕駛及一般火警仍能驅動實體負載。

- PIC18F4520，MPLAB X 5.40，XC8 3.10，PIC18Fxxxx_DFP 1.2.26。開啟 `ps5_lab.X` 執行 Build。程式空間 31,014 / 32,768 bytes，資料空間 858 / 1,536 bytes。
- HEX SHA-256 為 `905ae0f75423900dfd573064366bb63eb4141f422b474db2f32f53b45ed4eaff`。重新編譯結果與上次燒錄使用的編譯檔一致。比對上次留存的讀回檔，程式與設定一致，EEPROM 和 ID 與燒錄前相同。
- ESP32 使用 ESP-IDF v5.5.6、Bluepad32 `d49ff7afb30ea29317d913b1fdea4434515cfe6e`、BTstack `9edb5d82ea6ec4466a393415d65030929330acdf`。依 [Windows 腳本](../esp32/setup_esp32.bat) 的步驟準備 Bluepad32 與相依套件。該腳本會燒錄，僅需編譯時請勿直接執行。
- 在 Bluepad32 的 `examples` 下複製 `esp32` 範例，保留 `main/main.c`。把本專案 `esp32/my_platform.c` 複製到範例的 `main/`，以 `esp32/main_CMakeLists.txt` 取代範例的 `main/CMakeLists.txt`，將 `esp32/sdkconfig_firetruck.txt` 附加到新範例的 `sdkconfig.defaults`。在 ESP-IDF 環境進入新範例執行 `idf.py build`。本次以 ESP32 目標完成編譯，沒有更新實體板子。

## 在 macOS 或 Linux 重跑測試

在儲存庫根目錄執行 `sh ps5-firetruck-18/tools/check.sh`。需要 Python 3、gcc 和 cc，不必接硬體。涵蓋兩端語法及七組測試，包含 UART 按鍵與語音、感測器、LCD 重試、CSV、自動尋火、連線診斷及雙向馬達。自動尋火的兩種輸出設定均在主機模擬，並未開啟實車自動駕駛。
