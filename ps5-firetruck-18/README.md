# PS5 履帶消防車｜第 18 組

DualSense 經藍牙連到 ESP32（Bluepad32、ESP-IDF），再由 UART 19200 傳給 PIC18F4520（XC8）。PIC 控制履帶、燈光、警笛、感測器、水泵與雲台。

## 2026-12-16 試車進度

| 項目 | 測試結果 |
| --- | --- |
| 田宮 70168、DRV8833 | 架空試車時，前進和後退三檔都能啟動。一檔前進在起步前 150 ms 提高輸出。 |
| RC522 | 手把連線後亮紫燈。每次開機刷的第一張卡會成為本次鑰匙，解鎖亮藍燈，再刷一次上鎖。 |
| 火焰感測與水泵 | 已實測出水。火焰訊號解除後維持噴水約 3 秒。 |
| HY-SRF05 | 已收到距離資料。倒車有分段警示，仍需實車確認停車距離。 |
| SG90 | 電池供電時手把曾掉線，拔掉 SG90 後恢復。下圖的分線與電容方案待驗證。 |

## 首次試車

1. 先架空履帶，左搖桿回中。接線時斷電，切換到外部 5 V 前拔除 USB 及 USB–TTL 的供電線。
2. 手把連線、刷卡解鎖後，等左搖桿回中。序列埠的 `pad=1 ul=1 arm=1` 表示已可試車。
3. 左搖桿控制前後與轉向，R1 升檔、L1 降檔，△ 切換警笛，R3 切換大燈並讓雲台回中。
4. 試車版暫停方向鍵 ↑ 錄製與 ↓ 回放。UART 狀態回報仍啟用，詳見[通訊協定](AGENTS.md#6-通訊協定)。

## 供電圖

8 顆 AA 同時供給兩顆降壓板的輸入端。輸出端共地，**3 V 和 5 V 正極分開**。先確認兩路電壓，再接負載。

![整車供電與各支路](docs/power/vehicle.png)

[3 V 水泵與履帶接線](docs/power/pump.png) · [ESP32 供電](docs/power/esp32.png) · [PIC 供電](docs/power/pic.png)

### 待驗證的 SG90 分線

電表曾量到 5 V 支路降至約 4.6～4.7 V、ESP32 的 3V3 短暫降至約 3.1 V。尚未確認 ESP32 是否重啟。先讓 SG90 從 5 V 降壓板獨立拉一對供電線，保留共地及 PIC 第 18 腳訊號，再按圖測試電容。分別記錄刷卡、轉動雲台及水泵啟動時的電壓與連線狀態。

![SG90 三線及電容位置](docs/power/sg90.png)

[程式與腳位交接](AGENTS.md) · [PIC 原始碼](ps5_lab.X/main.c) · [ESP32 原始碼](esp32/my_platform.c) · [較早的 USB 測試圖](docs/wiring.html)

## 電腦端監看

使用裝有 pyserial 的 Python 3 環境。在本頁所在資料夾執行下列指令，將 `COM5` 換成清單中 ESP32 的 USB 序列埠。macOS 的名稱類似 `/dev/cu.usbserial-0001`。一次只開一個監看程式，按 Ctrl+C 結束。

```sh
python3 -m serial.tools.list_ports
python3 tools/monitor/drive.py COM5
python3 tools/monitor/sonar.py COM5
python3 tools/monitor/connection.py COM5
```

- `drive.py` 把 PIC 的左右履帶指令、檔位、火警和距離等存成 CSV。馬達實際轉速和水流仍需現場確認。
- `sonar.py` 顯示距離及警示等級。
- `connection.py` 顯示手把、刷卡及控制器重啟訊息。USB 供電會改變測試條件，不能據此判定電池供電是否穩定。

CSV 和紀錄檔存於本機 `tools/monitor/records/`，Git 會忽略該資料夾。
