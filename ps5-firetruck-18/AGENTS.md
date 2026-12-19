# AGENTS.md — 微算機期末專題 第 18 組「PS5 履帶消防車」

> 給組員和 Codex 的交接說明。現版為 LINK 30/55/80，見[實測紀錄與待辦](docs/progress.md)。主電池盒接頭曾熔損，排除電源故障前僅進行離線檢查。第 3 節及舊圖保留早期版本紀錄。
> 回覆、程式註解一律用**繁體中文**。

## 1. 專題概要

用 PS5 DualSense 手把遙控一台履帶消防車：

```
PS5 手把 ─藍牙─▶ ESP32（Bluepad32，純 ESP-IDF）─UART 19200─▶ PIC18F4520（XC8 / MPLAB X）
                                    ◀── "!R" 震動、"!L" 燈條、"S ..." 狀態 ───
```

- **PIC18F4520 是主控**：I/O、邏輯、計時都在 PIC 上，這是課程重點。
- **ESP32 只負責轉送**：手把資料打包給 PIC，PIC 的指令轉成手把震動和燈條；另外處理 NFC（RC522）。

### 硬性限制（不要改）
1. ESP32 **不能用 Arduino**，只用 ESP-IDF + Bluepad32。
2. PIC 用 **MPLAB X + XC8** 編譯，**PICkit 4** 燒錄。
3. 電池用 3 號鹼性電池 8 顆（約 12V），不用充電電池。
4. PIC、降壓模組、ESP32 放同一塊麵包板。另接 ISD1820 模組與喇叭。

## 2. Repo 結構

| 路徑 | 內容 |
|---|---|
| `ps5_lab.X/` | MPLAB X 專案（`main.c` + `nbproject/`）。用 MPLAB 直接開這個資料夾 |
| `ps5_lab.X/backup/` | 舊版程式，只當參考，**不要加進專案**（會 main 重複定義） |
| `esp32/my_platform.c` | ESP32 程式，放到 Bluepad32 的 `examples/esp32/main/` |
| `esp32/main_CMakeLists.txt` | 取代 Bluepad32 範例的 `main/CMakeLists.txt` |
| `esp32/sdkconfig_firetruck.txt` | 追加到 `sdkconfig.defaults` 的設定 |
| `esp32/setup_esp32.bat` | Windows 一鍵：找 ESP-IDF → clone Bluepad32 → 套 patch → 放程式 → build/flash/monitor |
| `docs/power/` | [整車供電與細部圖](README.md#供電圖)，SG90 分線待驗證 |
| `docs/wiring.html` | 早期 USB 測試圖（僅供參考） |
| `tools/mock_pic/`, `tools/mock_esp/` | 沒有硬體時用 gcc 做語法檢查的假標頭檔 |

線上文件（作者分享後才看得到）：
- 電路圖：https://claude.ai/artifact/XoNzgKRQPGTKFkTXB37D2R
- 元件逐一測試流程（含結果紀錄表）：https://claude.ai/artifact/NQtoMHCrTM8ryDUD7DCTRj

## 3. 2026-12-16 履帶試車

- 本次新版保留一檔起步修正。以下為先前架空試車紀錄。解鎖後先將左搖桿回中，看到 `arm=1` 再試車。R1 升檔，L1 降檔。三檔前進及後退都已在架空狀態測通。方向鍵錄製及回放暫停，UART 持續回報。
- 火焰感測已能啟動實體水泵。3 V 降壓板並聯供給水泵控制電路及 DRV8833，5 V 降壓板供給 PIC、ESP32 開發板與 SG90。所有 GND 相通，兩路 OUT+ 分開。
- 電池供電時手把曾斷線，拔除 SG90 後恢復。分線及 470 µF 電容仍待測試，見 [SG90 接線](docs/power/sg90.png)。

### 倒車雷達（2026-12-15）

此版已啟用 NFC（f2 bit5 表示刷卡），刷卡長震與警笛各自優先。HY-SRF05 的 OUT 留空。手動倒車時，rad=0 靜音、1 慢、2 中、3 快、4 長鳴。門檻依序為 50、30、15、5 cm（含）。stop=1 時兩側輸出歸零。持續後拉時，近距離停車需回到有效距離至少 8 cm 才解除。d=0 無回應時禁止倒車，d=999 代表超出範圍。

### 先前測試紀錄（2026-12-14）

照「元件逐一測試流程」進行中，**第 0～6 步已通過**。履帶馬達還沒到。

| 步驟 | 項目 | 狀態 |
|---|---|---|
| 0–2 | 電源、電位轉換、PIC 開機 | ✅ |
| 3 | ESP32 + PS5 手把 | ✅（連線後燈條藍色，終端機有 `x= y= ... unlocked`） |
| 4 | ESP32 → PIC（經電位轉換模組 RXO→RXI） | ✅ `bad=0` |
| 5 | PIC → ESP32（1k/2k 分壓） | ✅ 終端機出現 `PIC: S ...` |
| 6 | 4 顆警示燈、大燈、噴水 LED、蜂鳴器、△ 警笛、R1/L1 換檔嗶聲、有火警報 | ✅ |
| 7 | 火焰模組 AO | 進行中：接模組時要**拔掉第 3 腳的 9.1kΩ 上拉** |
| 8 | RC522 | 排針未焊，`NFC_ENABLE 0` |
| 9–10 | 電池盒、LM2596 | 進行中：LM2596 還沒確認調到 5.0V，**調好前 OUT 不可接麵包板** |
| 11–13 | LCD、超音波、SG90 | 已接（SG90 除外）未測；SG90 等電池＋LM2596 供電再接 |

韌體：PIC `main.c` 已含「連線判斷用 int16_t 比較」修正（修好 △ 警笛一開就被關掉、4 顆燈偶爾閃一下）並已燒錄。ESP32 為 `NFC_ENABLE 0`、`WIFI_ENABLE 0`。

### 測試時踩過的雷（接線前必看）
1. **第 3 腳不可直接接 5V**：沒接火焰模組時要經 9.1kΩ（~10kΩ）上拉。直接接 5V 時，拿 GND 碰第 3 腳＝5V 短路，TTL 紅線發燙、電腦 USB 斷電（滑鼠也卡）。
2. **電源電容用 10~100µF**：1000µF 插電瞬間湧入電流會讓電腦 USB 斷電。
3. **蜂鳴器保護**：有源 DC6V 蜂鳴器 + 接 +5V、− 接 A 排；A 排用跳線直接接 33、37 腳（**不要串 220Ω**，串了電壓不夠、完全不響）。D5LC20（雙二極體 TO-220）**中腳＝陰極接 +5V、左腳接 A 排、右腳不接**，當飛輪二極體；旁邊 100µF。沒加保護時按 △ 會讓 ESP32 的 USB 斷線重開（`POWERON_RESET`）。
4. **LED 不亮先查短腳有沒有真的接到 GND**（麵包板接觸不良、GND 排中間斷開）。用探針一碰就會亮＝接觸不良。
5. 任何零件或 TTL 紅線**發燙＝短路**，立刻拔 TTL 線，一條一條接回找原因。
6. 用 LED 測 12V 電池盒：電阻要**串在電池和 LED 中間**、≥1kΩ（建議 9.1kΩ），插在麵包板上再接電池，不要用手拿著碰。
7. ESP32 用 USB 時拔掉 VIN。改用外部 5 V 供電前拔除 USB 及 TTL 供電線。PICkit 只在燒錄時插。

### 零件替代（已決定）
- 1N5819 → 用手上的 **20V 5A 蕭特基**（或 1N4007）。1N4106 是 12V 稽納，只適合小水泵的保護二極體。
- S8050 → **2N2219A**（TO-39 金屬殼，凸片旁是 E，順時針 B、C，外殼＝C）。
- Sharp GP2Y0A21 → 改用 FC-51 紅外避障或第二顆 HC-SR04（程式還沒寫）。
- 現有水泵已在 3 V 支路出水，銘牌規格未確認。

## 4. 編譯與燒錄

### PIC
- 裝置 PIC18F4520，XC8，內部振盪 4 MHz（`OSC = INTIO67`），`MCLRE = OFF`。
- MPLAB 開 `ps5_lab.X`，按 **Make and Program Device**。
- 用 TTL 供電時，Project Properties → PICkit 4 → Power 要**關掉**「Power target circuit from PICkit 4」。

### ESP32（Windows）
- ESP-IDF **v5.5.x** 裝在 `C:\Espressif`（Offline Installer）。6.0 以上路徑不同，腳本找不到。
- 雙擊 `esp32/setup_esp32.bat` 即可：它會用 `C:\Espressif\tools\idf-python` 和 `idf-git`、第一次執行 `install.bat` 建 Python 環境、clone Bluepad32 到 `%USERPROFILE%\bluepad32`、套 `external/patches/*.patch`、放程式、`idf.py build flash monitor`。
- 晶片要是 ESP32（WROOM-32），C3/S3 沒有傳統藍牙，PS5 手把連不上。
- 已踩過的坑：
  - 藍牙＋Wi-Fi 一起開會 **IRAM 溢位約 19KB** → `sdkconfig_firetruck.txt` 把 Wi-Fi/FreeRTOS 的 IRAM 最佳化關掉、改 `-Os`、分割區改 `SINGLE_APP_LARGE`。
  - ESP-IDF 開 `-Werror`：沒用到的 `static const` 會編譯失敗 → 加 `__attribute__((unused))`。
  - `No serial ports found`：ESP32 的 USB 沒插好或是只能充電的線。
  - 終端機離開監看：Ctrl + ]。

## 5. 接線（目前版本）

本版 DRV8833 已配合實車，OUT1 與 OUT2 對調、OUT3 與 OUT4 對調，請勿再換一次。原 PIC 訊號與供電腳位不變。對照 docs/drv8833-swap.png。馬達輸出的正負方向只在 motor_set 轉換。前後都採慢衰減。前進由 CCP 輸出，倒車由 Timer0 每 1 ms 獨立調變 RD0 與 RD2，MAN 模式雙側同向前進及後退的滿推指令為 30、55、80%。原地轉向及自動行程不加力。馬達電源 3.0 V。測試指令為 python3 tools/test_slow_forward.py。第 3 節為換線前的歷史紀錄。

新增接線與測試請見 [LCD、感光大燈和 0870](docs/lcd-sensors.md)。上版 RB5 為輸出，更新 PIC 後才能接紅外線 OUT。

PIC 缺口朝上：左排 1→20 由上往下，右排 21→40 由下往上。

| 腳 | 名稱 | 用途 |
|---|---|---|
| 1 | MCLR | PICkit 1 |
| 2 | RA0/AN0 | 留空，已取消 LM35。舊版韌體的 t 值請忽略。 |
| 3 | RA1/AN1 | 火焰 AO；沒接模組時經 **9.1kΩ** 接 +5V（不可直接接 5V、不可浮接） |
| 4 | RA2/AN2 | 電池分壓 20k/10k（之後，`USE_BATT`） |
| 7 | RA5/AN4 | 5 V → 光敏電阻 → RA5 → 9.1 kΩ 或 10 kΩ → GND |
| 8 | RE0 | 經獨立 1 kΩ 接 5 V ISD1820 的 REC。不能與第 15 腳共用電阻或相通的麵包板孔。 |
| 11、32 | VDD | +5V，各與 12、31 之間並 0.1µF 或電解電容 |
| 12、31 | VSS | GND |
| 15 | RC0 | 經 1 kΩ 接 5 V ISD1820 的 PLAYE，模組與 PIC 共地，喇叭只接 SP+ 和 SP− |
| 16、17、19、20、21 | RC1、RC2、RD0、RD1、RD2 | DRV8833 依序為 IN3、IN1、IN2、休眠控制、IN4。第 20 腳為韌體的 SLP 訊號，試車板的 EEP 依實際接法確認 |
| 18 | RC3 | SG90 訊號（Timer1 軟體 PWM） |
| 22 | RD3 | 大燈 ×2（各串 330Ω） |
| 23 | RC4 | 超音波 Trig |
| 24 | RC5 | 超音波 Echo（5V，直接接） |
| 25 | RC6/TX | → 1kΩ → ESP32 GPIO16；GPIO16 → 2kΩ → GND |
| 26 | RC7/RX | ← 電位轉換模組 RXI（HV 側）；模組 RXO（LV 側）← ESP32 GPIO17。模組 HV=5V、LV=ESP32 3V3、GND 都接 |
| 27–30 | RD4–RD7 | 警示燈 4、3、2、1（各串 470Ω~1kΩ；△ 同時切換警笛與紅藍交閃，保留火警和斷線提示） |
| 33、37 | RB0、RB4 | 有源蜂鳴器「−」經 A 排直接接兩腳（「+」接 +5V）；D5LC20 中腳 +5V、左腳 A 排；旁並 100µF |
| 34 | RB1 | 經 220 Ω 接 2N2219 的 B，9.1 kΩ 下拉。水泵紅線接 3 V，黑線接 C，E 共地。D5LC20U 並接水泵，見[圖](docs/power/pump.png) |
| 35、36 | RB2、RB3 | LCD1602 I2C 背板 SDA、SCL（軟體 I2C） |
| 38 | RB5 | 0870 OUT，低電位有效。新版設為輸入並使用 PORTB 弱上拉 |
| 39、40 | RB6、RB7 | PICkit PGC、PGD |

ESP32：GPIO17 = TX2 → PIC 26；GPIO16 = RX2 ← 分壓點；RC522 = SDA 5、SCK 18、MOSI 23、MISO 19、RST 4、3.3V 接 ESP32 3V3（不能接 5V）。所有 GND 共地。

PICkit 4 接頭（▲ = 第 1 腳）：1 MCLR → PIC 1，2 VDD → +5V，3 GND，4 PGD → PIC 40，5 PGC → PIC 39，6~8 不接。

## 6. 通訊協定

ESP32 → PIC，每 20 ms 一包 7 bytes（19200 8N1）：
```
0xAA, x, y, rx, f1, f2, chk(= x^y^rx^f1^f2)
x,y,rx: int8 -100..100（左搖桿 X、Y 往前為正，右搖桿 X）
f1: bit0 已連線, bit1 ○, bit2 ←, bit3 →, bit4 ×, bit5 △, bit6 L1, bit7 R1
f2: bit0 □, bit1 ↑ 手動噴水, bit2 ↓ 播放錄音, bit3 R3, bit4 已解鎖, bit5 有效刷卡事件（持續 250 ms）
```
PIC 獨立處理 f1 的 bit1（○ 錄音），忽略 bit2～4（←、→、×）。按鍵與搖桿分開確認連續兩包，左搖桿回中立即採用；超過 500 ms 沒有合法封包＝斷線（4 顆警示燈慢閃）。

PIC → ESP32（文字行）：`!R ms` 震動（可選第二參數強度 1～255，預設 192）、`!L r g b` 燈條、每 0.5 秒 `S ul= pad= bz= md= sr= g= l= r= fl= fi= pm= ag= hl= ldr= ir= fs= rc= rn= bad= d= rad= arm= stop=`。ESP32 每 2 秒把 `S` 行印成 `PIC: ...`；其他行（如 `LCD 0x27`）直接印出。`d=` 為超音波公分（0 = 模組沒回應，999 = 超出範圍）。

`pm` 是水泵指令，0 關、1 手動、2 火警或延時。僅接受已連線且已解鎖的手動請求，先放開 ↑，再連續兩包按下才啟動。放開一包即解除，失聯或上鎖後必須重新放開。自動噴水優先，火焰消失後延續 3 秒。錄製及回放仍暫停，日後恢復時要避開 ↑、↓。

手動噴水從關閉切換到啟動，或解鎖後先放開 ↓ 再連續兩包按下，RC0 輸出 80 ms 高脈衝，UART 另送一行 `VOICE PLAYE`。長按只觸發一次，火警自動啟動水泵及切回手動時不重播。短按 □ 切換雲台巡邏（md=1），長按 □ 進入或中止尋火（預設乾跑），△ 切換警笛（sr=1）。

`ul` 表示解鎖，`pad` 表示手把連線，`bz` 為蜂鳴器啟動計數，`arm` 表示已通過回中檢查，`stop` 表示倒車被阻擋。`ldr` 是光敏原始值，`ir` 是前方觸發狀態，`fs` 是前進停車鎖。三欄為新增的 UART 文字欄位，ESP32 透傳且不改變 7 位元組控制封包。

## 7. 程式重點

### PIC `ps5_lab.X/main.c`

- `USE_VOICE_REC` 預設隨 `USE_VOICE` 啟用。○ 解鎖後先放開，連續按住至少 1000 ms 並收到有效按住封包後，RE0 才拉高。UART 可看到 `VOICE REC ON` 和 `VOICE REC OFF`。LCD 的 RECORDING 表示 PIC 輸出錄音指令。模組記憶體錄滿時會自行結束。
- 放開、上鎖、失聯、100 ms 沒收到有效封包、按 ↑／↓／□ 或啟泵會取消錄音，須重新放開 ○。尋火中不錄音。燒錄只寫 PIC，不會改動 ISD1820 的音檔。真正錄音會覆蓋舊內容。

- 開頭的功能開關：`USE_VOICE 1`、`USE_MOTOR 1`、`USE_FLAME 1`、`USE_BATT 0`、`USE_LDR 1`（全自動，R3 只讓雲台退出巡邏並回正）、`USE_FRONT_IR 1`、`USE_LCD 1`、`USE_SONAR 1`、`BUZZER_ACTIVE 1`、`BUZZER_LOWSIDE 1`。**沒接的感測器要設 0**，浮接的類比腳會亂觸發。
- 中斷：Timer0 = 1 ms tick（每格 4 µs，`us_now()` 用它量超音波）、Timer1 = 伺服脈衝、Timer3 = 蜂鳴器、UART RX = 組封包。Timer1 單獨走高優先中斷，其餘走低優先。
- main loop 非阻塞（`(uint16_t)(now - t_x) >= 週期`）。目前最長的阻塞：超音波每 0.1 秒最多約 30 ms、LCD 每 250 ms 約 20 ms。
- 與低優先中斷共用的多位元組資料用 GIEL 保護。只有更新伺服脈寬時短暫關閉 GIEH，EEPROM 解鎖序列須同時保護兩級。
- 軟體 I2C 用 TRISB2/3 模擬開汲極（LAT = 0）；蜂鳴器在 ISR 裡改 LATB0/LATB4。
- 可調參數：`FLAME_TH`（預設 300，看 `fl=` 調）、`SERVO_*`、`LDR_*`、`BATT_LOW_MV`、`LINK_TIMEOUT_MS`。

### ESP32 `esp32/my_platform.c`
- `NFC_ENABLE`（目前 1）、`WIFI_ENABLE`（目前 0）在檔案開頭。
- `pic_uart_task`：送封包、解析 PIC 文字行。`nfc_task`：簡易 MFRC522 讀 UID。`wifi_task`：SoftAP「FireTruck-18」＋儀表板 `192.168.4.1`。
- 手把連上後停止藍牙掃描（讓出天線），斷線後重新掃描。

### 沒有硬體時的檢查
```
gcc -std=c99 -ffreestanding -Wall -Wextra -Wno-unknown-pragmas -fsyntax-only -Itools/mock_pic ps5_lab.X/main.c
gcc -std=gnu17 -Wall -Wextra -Werror -Wno-unused-parameter -Wno-sign-compare -fsyntax-only -Itools/mock_esp esp32/my_platform.c
```
真正的編譯以 MPLAB/XC8 和 `idf.py build` 為準。

## 8. TODO
0. 優先處理八顆 AA 盒接頭熔損。檢查主電源接點、分線、兩路正極有無誤接及過流保護，替換受損件。SG90 分線加電容仍曾掉線。記錄 UART LOST 和 BT LOST，避免把兩者都當成藍牙故障。
1. 比較拔除 SG90、獨立拉線、再加電容三種狀態。記錄 5 V、3V3、手把斷線與 ESP32 重啟訊息。重測刷卡、雲台及水泵同時工作時的穩定性。
2. 實車低速確認倒車雷達的距離和停車門檻，檢查偶發跳值。前方避障待實測 OUT 極性、觸發距離及回中解除。
3. 記錄光敏電阻的 `ldr=` 及火焰模組的 `fl=` 範圍，按實測調整門檻。確認 LCD 的 I2C 位址並更新設計報告。
4. 電池監測分壓線路確認後才開啟 `USE_BATT`。評估電池總開關與蜂鳴器電晶體驅動。
5. 完成實車測試後再評估恢復 EEPROM 錄製與回放。

## 9. 給 Codex 的規則
- 繁體中文回覆與註解；不要用 Arduino API。
- PIC 程式：C99、不用 `float`、不用 `printf`、不用動態記憶體。
- 改封包格式時 `main.c` 和 `my_platform.c` 一起改，並更新本檔第 6 節。
- 新增零件：加 `USE_xxx` 開關、更新第 5 節，確認不和既有腳位衝突（RC3 伺服、RB2/RB3 I2C、RB6/RB7 PICkit、RC4/RC5 超音波）。
- 不要動 `#pragma config`，除非清楚原因。
- 每次改完跑第 7 節的語法檢查。
