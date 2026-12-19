/*
 * my_platform.c — 第 18 組 PS5 履帶消防車：ESP32 端（純 ESP-IDF + Bluepad32，不使用 Arduino）
 * 「控制台展示版」：配合 PIC 的 console 版 main.c（7 bytes 封包）
 *
 * 放在 bluepad32/examples/esp32/main/my_platform.c，取代原本的檔案。
 * main/CMakeLists.txt 的 REQUIRES 要加上：driver esp_wifi esp_netif esp_event esp_http_server nvs_flash
 *
 * 功能：
 *   1. Bluepad32 連 PS5 手把，每 20 ms 從 UART2 (TX=GPIO17) 送 7 bytes 給 PIC：
 *        0xAA, x, y, rx, f1, f2, chk(= x^y^rx^f1^f2)
 *        x, y, rx : 左搖桿 X、Y，右搖桿 X，-100~+100
 *        f1 : bit0 已連線, bit1 ○, bit2 ←, bit3 →, bit4 ×, bit5 △, bit6 L1, bit7 R1
 *        f2 : bit0 □, bit1 ↑, bit2 ↓, bit3 R3, bit4 已解鎖
 *   2. 收 PIC (GPIO16，經 1k/2k 分壓) 的指令：
 *        "!R ms" 震動、"!L r g b" 燈條、"S k=v ..." 狀態（pm=0 關泵、1 手動、2 自動）
 *   3. RC522 NFC 刷卡解鎖（SPI：SCK 18、MISO 19、MOSI 23、SDA 5、RST 4，VCC 3.3V）
 *        KEY_UID 全為 0 時：開機後刷的第一張卡就是鑰匙；同一張卡再刷一次 = 上鎖
 *        USB 序列埠會印出卡號，想固定鑰匙就把卡號填進 KEY_UID
 *   4. Wi-Fi 熱點「FireTruck-18」（密碼 firetruck18），手機開 http://192.168.4.1 看儀表板
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include <uni.h>
#include "btstack_run_loop.h"

#include "driver/uart.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

/* ---------------- 功能開關 ---------------- */
#define NFC_ENABLE    1         /* 開機先上鎖，刷鑰匙卡後才接受手把控制 */
#define WIFI_ENABLE   0         /* 藍牙不穩時先改成 0 */
static const uint8_t KEY_UID[] __attribute__((unused)) = { 0, 0, 0, 0 };   /* 可填完整的 4、7 或 10 位元組卡號 */
_Static_assert(sizeof(KEY_UID) == 4 || sizeof(KEY_UID) == 7 || sizeof(KEY_UID) == 10, "UID length");

/* ---------------- 腳位與參數 ---------------- */
#define PIC_UART      UART_NUM_2
#define PIC_BAUD      19200
#define PIC_TX_PIN    17
#define PIC_RX_PIN    16
#define SEND_MS       20
#define DEADZONE      8

#define RC_SCK        18
#define RC_MISO       19
#define RC_MOSI       23
#define RC_CS         5
#define RC_RST        4

#define AP_SSID       "FireTruck-18"
#define AP_PASS       "firetruck18"

/* 封包旗標 */
#define F_CONNECTED 0x01
#define F_CIRCLE    0x02
#define F_LEFT      0x04
#define F_RIGHT     0x08
#define F_CROSS     0x10
#define F_TRIANGLE  0x20
#define F_L1        0x40
#define F_R1        0x80
#define F2_SQUARE   0x01
#define F2_UP       0x02
#define F2_DOWN     0x04
#define F2_R3       0x08
#define F2_UNLOCK   0x10
#define F2_NFC_TAP  0x20

/* DualSense 方向鍵 (uni_gamepad_t.dpad) */
#define DPAD_UP_BIT    0x01
#define DPAD_DOWN_BIT  0x02
#define DPAD_RIGHT_BIT 0x04
#define DPAD_LEFT_BIT  0x08

/* ---------------- 共用狀態 ---------------- */
static volatile int8_t  g_x = 0, g_y = 0, g_rx = 0;
static volatile uint8_t g_f1 = 0, g_f2 = 0;
static volatile uint8_t g_unlocked = NFC_ENABLE ? 0 : 1;
static volatile uint16_t g_rumble_ms = 0;
static uint8_t g_rumble_strength = 192;
static uint16_t g_key_rumble_ms;
static int64_t g_tap_until_us;
static int64_t g_key_rumble_until_us;
static volatile uint8_t g_lb_req = 0;
static volatile uint8_t g_lb_r = 0, g_lb_g = 0, g_lb_b = 255;
static uni_hid_device_t* g_pad = NULL;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static char g_status[160] = "";            /* PIC 最後一行 "S ..." */
static int64_t g_status_us = 0;
static char g_last_uid[21] = "--";

static int8_t scale_axis(int32_t v)
{
    int32_t p = v * 100 / 512;
    if (p > 100) p = 100;
    if (p < -100) p = -100;
    if (p > -DEADZONE && p < DEADZONE) p = 0;
    return (int8_t)p;
}

/* ================= UART：送封包給 PIC、收 PIC 的文字 ================= */
static void pic_uart_task(void* arg)
{
    uint8_t pkt[7];
    uint8_t buf[64];
    char line[160];
    int len = 0;

    (void)arg;
    while (1) {
        uint8_t buttons = g_f1;
        int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&g_mux);
        int allow_input = (buttons & F_CONNECTED) && g_unlocked;
        uint8_t tap = now < g_tap_until_us ? F2_NFC_TAP : 0;
        portEXIT_CRITICAL(&g_mux);
        /* 上鎖時送固定的中立封包，移動中的搖桿也能通過 PIC 的連續兩包確認。 */
        pkt[0] = 0xAA;
        pkt[1] = allow_input ? (uint8_t)g_x : 0;
        pkt[2] = allow_input ? (uint8_t)g_y : 0;
        pkt[3] = allow_input ? (uint8_t)g_rx : 0;
        pkt[4] = allow_input ? buttons : buttons & F_CONNECTED;
        pkt[5] = allow_input ? (uint8_t)(g_f2 | F2_UNLOCK) : 0;
        pkt[5] |= tap;   /* 手把離線或上鎖時，PIC 仍要收到有效刷卡提示。 */
        pkt[6] = pkt[1] ^ pkt[2] ^ pkt[3] ^ pkt[4] ^ pkt[5];
        uart_write_bytes(PIC_UART, (const char*)pkt, sizeof(pkt));

        int n = uart_read_bytes(PIC_UART, buf, sizeof(buf), pdMS_TO_TICKS(SEND_MS));
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r') continue;
            if (c == '\n') {
                line[len] = '\0';
                if (len >= 2 && line[0] == '!' && line[1] == 'R') {
                    int ms = 200;
                    int strength = 192;
                    int fields = sscanf(line + 2, "%d %d", &ms, &strength);
                    if (fields < 1 || strength < 1 || strength > 255) {
                        len = 0;
                        continue;
                    }
                    if (ms < 50) ms = 50;
                    if (ms > 2000) ms = 2000;
                    portENTER_CRITICAL(&g_mux);
                    /* 雷達脈衝只在解鎖時有效，刷卡長震結束後不補播。 */
                    if (fields == 1 || (g_unlocked && !g_key_rumble_ms && now >= g_key_rumble_until_us)) {
                        g_rumble_ms = (uint16_t)ms;
                        g_rumble_strength = (uint8_t)strength;
                    }
                    portEXIT_CRITICAL(&g_mux);
                } else if (len >= 2 && line[0] == '!' && line[1] == 'L') {
                    int r = 0, g = 0, b = 0;
                    if (sscanf(line + 2, "%d %d %d", &r, &g, &b) == 3) {
                        g_lb_r = (uint8_t)r; g_lb_g = (uint8_t)g; g_lb_b = (uint8_t)b;
                        g_lb_req = 1;
                    }
                } else if (len >= 2 && line[0] == 'S' && line[1] == ' ') {
                    portENTER_CRITICAL(&g_mux);
                    strncpy(g_status, line, sizeof(g_status) - 1);
                    g_status[sizeof(g_status) - 1] = '\0';
                    g_status_us = esp_timer_get_time();
                    portEXIT_CRITICAL(&g_mux);
                    {   /* 每 2 秒把 PIC 的狀態印到序列埠，方便除錯 */
                        static uint8_t n = 0;
                        if (++n >= 4) { n = 0; printf("PIC: %s\n", line); }
                    }
                } else if (len > 0) {
                    printf("%s\n", line);
                }
                len = 0;
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = c;
            } else {
                len = 0;
            }
        }
    }
}

static void pic_uart_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = PIC_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(PIC_UART, 512, 256, 0, NULL, 0);
    uart_param_config(PIC_UART, &cfg);
    uart_set_pin(PIC_UART, PIC_TX_PIN, PIC_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    xTaskCreatePinnedToCore(pic_uart_task, "pic_uart", 4096, NULL, 5, NULL, 1);
}

/* ================= RC522（MFRC522）簡易驅動：只讀卡號 ================= */
#if NFC_ENABLE
/* 在藍牙執行緒直接送出，手把靜置時也不必等下一包按鍵資料。 */
static bool key_callback_queued;
static void play_key_feedback(void* context)
{
    (void)context;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_mux);
    uni_hid_device_t* pad = g_pad;
    uint16_t ms = g_key_rumble_ms;
    key_callback_queued = false;
    g_key_rumble_ms = 0;
    if (pad && ms) g_key_rumble_until_us = now + (int64_t)ms * 1000;
    portEXIT_CRITICAL(&g_mux);
    if (pad && ms && pad->report_parser.play_dual_rumble) {
        pad->report_parser.play_dual_rumble(pad, 0, ms, 0xC0, 0xC0);
        printf("NFC: 已送出手把震動 %u ms\n", (unsigned)ms);
    }
}
static btstack_context_callback_registration_t key_callback = { .callback = play_key_feedback };

#define RC_CommandReg    0x01
#define RC_ComIEnReg     0x02
#define RC_ComIrqReg     0x04
#define RC_ErrorReg      0x06
#define RC_FIFODataReg   0x09
#define RC_FIFOLevelReg  0x0A
#define RC_ControlReg    0x0C
#define RC_BitFramingReg 0x0D
#define RC_ModeReg       0x11
#define RC_TxControlReg  0x14
#define RC_TxASKReg      0x15
#define RC_RFCfgReg      0x26
#define RC_TModeReg      0x2A
#define RC_TPrescalerReg 0x2B
#define RC_TReloadRegH   0x2C
#define RC_TReloadRegL   0x2D
#define RC_VersionReg    0x37

static spi_device_handle_t s_rc;

static void rc_write(uint8_t reg, uint8_t val)
{
    spi_transaction_t t = { 0 };
    t.length = 16;
    t.flags = SPI_TRANS_USE_TXDATA;
    t.tx_data[0] = (uint8_t)((reg << 1) & 0x7E);
    t.tx_data[1] = val;
    spi_device_polling_transmit(s_rc, &t);
}

static uint8_t rc_read(uint8_t reg)
{
    spi_transaction_t t = { 0 };
    t.length = 16;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    t.tx_data[0] = (uint8_t)(((reg << 1) & 0x7E) | 0x80);
    t.tx_data[1] = 0;
    spi_device_polling_transmit(s_rc, &t);
    return t.rx_data[1];
}

static void rc_set(uint8_t reg, uint8_t mask)   { rc_write(reg, rc_read(reg) | mask); }
static void rc_clear(uint8_t reg, uint8_t mask) { rc_write(reg, rc_read(reg) & (uint8_t)~mask); }

enum { RC_NO_RESPONSE = -1, RC_BAD_FRAME = -2 };

/* 僅把讀卡器計時器逾時視為無回應，傳輸錯誤另行回報。 */
static int rc_transceive(const uint8_t* send, int send_len, uint8_t* back, int back_max)
{
    rc_write(RC_CommandReg, 0x00);          /* Idle */
    rc_write(RC_ComIrqReg, 0x7F);           /* 清中斷旗標 */
    rc_write(RC_FIFOLevelReg, 0x80);        /* 清 FIFO */
    for (int i = 0; i < send_len; i++) rc_write(RC_FIFODataReg, send[i]);
    rc_write(RC_CommandReg, 0x0C);          /* Transceive */
    rc_set(RC_BitFramingReg, 0x80);         /* StartSend */

    int64_t t0 = esp_timer_get_time();
    uint8_t irq;
    do {
        irq = rc_read(RC_ComIrqReg);
        if (irq & 0x03) break;              /* 計時器或錯誤中斷 */
        if (esp_timer_get_time() - t0 > 30000) break;
    } while (!(irq & 0x20));                /* RxIRq 表示已接收 */
    rc_clear(RC_BitFramingReg, 0x80);

    if ((irq & 0x02) || (rc_read(RC_ErrorReg) & 0x1B)) return RC_BAD_FRAME;
    if (!(irq & 0x20)) return (irq & 0x01) ? RC_NO_RESPONSE : RC_BAD_FRAME;
    int n = rc_read(RC_FIFOLevelReg);
    if (n > back_max || (rc_read(RC_ControlReg) & 0x07)) return RC_BAD_FRAME;
    for (int i = 0; i < n; i++) back[i] = rc_read(RC_FIFODataReg);
    return n;
}

/* ISO 14443-A 的 SELECT 命令及回應使用 CRC_A，低位元組先送。 */
static uint16_t rc_crc_a(const uint8_t* data, int n)
{
    uint16_t crc = 0x6363;
    for (int i = 0; i < n; i++) {
        uint8_t b = (uint8_t)(data[i] ^ crc);
        b ^= (uint8_t)(b << 4);
        crc = (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
    }
    return crc;
}

/* 每次輪詢重新開射頻場，使停在感應區的卡片也可從頭辨識。一次讀一張。 */
static int rc_read_uid(uint8_t uid[10])
{
    uint8_t cmd[9], back[5];
    int length = 0;
    rc_clear(RC_TxControlReg, 0x03);
    vTaskDelay(pdMS_TO_TICKS(20));
    rc_set(RC_TxControlReg, 0x03);
    vTaskDelay(pdMS_TO_TICKS(20));
    rc_write(RC_BitFramingReg, 0x07);       /* REQA 只送 7 bits */
    cmd[0] = 0x26;
    int n = rc_transceive(cmd, 1, back, sizeof(back));
    if (n != 2) return n == RC_NO_RESPONSE ? 0 : RC_BAD_FRAME;
    rc_write(RC_BitFramingReg, 0x00);
    for (int level = 0; level < 3; level++) {
        cmd[0] = (uint8_t)(0x93 + 2 * level);
        cmd[1] = 0x20;
        if (rc_transceive(cmd, 2, back, sizeof(back)) != 5 ||
            (uint8_t)(back[0] ^ back[1] ^ back[2] ^ back[3]) != back[4]) return RC_BAD_FRAME;
        cmd[1] = 0x70;
        memcpy(cmd + 2, back, 5);
        uint16_t crc = rc_crc_a(cmd, 7);
        cmd[7] = (uint8_t)crc;
        cmd[8] = (uint8_t)(crc >> 8);
        if (rc_transceive(cmd, 9, back, sizeof(back)) != 3 ||
            rc_crc_a(back, 1) != (uint16_t)(back[1] | ((uint16_t)back[2] << 8))) return RC_BAD_FRAME;
        if (!(back[0] & 0x04)) {
            memcpy(uid + length, cmd + 2, 4);
            return length + 4;
        }
        if (cmd[2] != 0x88 || level == 2) return RC_BAD_FRAME;
        memcpy(uid + length, cmd + 3, 3);
        length += 3;
    }
    return RC_BAD_FRAME;
}

static int rc_init(void)
{
    gpio_reset_pin(RC_RST);
    gpio_set_direction(RC_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(RC_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(RC_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    spi_bus_config_t bus = {
        .mosi_io_num = RC_MOSI, .miso_io_num = RC_MISO, .sclk_io_num = RC_SCK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
    };
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 4 * 1000 * 1000, .mode = 0, .spics_io_num = RC_CS, .queue_size = 2,
    };
    if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK ||
        spi_bus_add_device(SPI3_HOST, &dev, &s_rc) != ESP_OK) {
        printf("NFC: SPI 初始化失敗，請檢查 RC522 接線後重新上電。\n");
        return 0;
    }

    rc_write(RC_CommandReg, 0x0F);          /* 軟體重置 */
    vTaskDelay(pdMS_TO_TICKS(50));
    rc_write(RC_TModeReg, 0x8D);
    rc_write(RC_TPrescalerReg, 0x3E);
    rc_write(RC_TReloadRegL, 30);
    rc_write(RC_TReloadRegH, 0);
    rc_write(RC_TxASKReg, 0x40);
    rc_write(RC_ModeReg, 0x3D);
    rc_write(RC_RFCfgReg, 0x70);            /* 接收增益最大 */
    rc_set(RC_TxControlReg, 0x03);          /* 開天線 */
    uint8_t version = rc_read(RC_VersionReg);
    printf("NFC: RC522 version 0x%02X\n", version);
    if (version == 0x00 || version == 0xFF) {
        printf("NFC: 讀不到 RC522。斷電後檢查 3V3、共地、排針與 SPI 線，再重新上電。\n");
        return 0;
    }
    return 1;
}

static void nfc_task(void* arg)
{
    uint8_t key[10] = {0}, uid[10];
    int key_len = 0, removed_samples = 0, card_present = 0;
    (void)arg;
    if (memcmp(key, KEY_UID, sizeof(KEY_UID)) != 0) {
        memcpy(key, KEY_UID, sizeof(KEY_UID));
        key_len = sizeof(KEY_UID);
    }
    if (!rc_init()) {
        vTaskDelete(NULL);
        return;
    }
    printf("NFC: 已上鎖。%s\n", key_len ? "請刷鑰匙卡。" : "請刷本次開機要用的第一張鑰匙卡。");
    while (1) {
        int uid_len = rc_read_uid(uid);
        if (uid_len == 0) {
            if (removed_samples < 3) removed_samples++;
            if (removed_samples == 3) card_present = 0;
        } else {
            removed_samples = 0;
        }
        if (uid_len > 0 && !card_present) {
            char text[sizeof(g_last_uid)];
            card_present = 1;
            for (int i = 0; i < uid_len; i++) snprintf(text + 2 * i, 3, "%02X", uid[i]);
            portENTER_CRITICAL(&g_mux);
            memcpy(g_last_uid, text, 2 * uid_len + 1);
            portEXIT_CRITICAL(&g_mux);
            printf("NFC: 卡號 %s\n", text);
            if (!key_len) {                 /* 第一張卡當鑰匙 */
                memcpy(key, uid, uid_len);
                key_len = uid_len;
                printf("NFC: 這張卡已設為鑰匙\n");
            }
            if (uid_len == key_len && memcmp(key, uid, uid_len) == 0) {
                int64_t now = esp_timer_get_time();
                portENTER_CRITICAL(&g_mux);
                g_unlocked = !g_unlocked;
                g_tap_until_us = now + 250000;  /* 重送同一次事件，容許少量掉包。 */
                g_rumble_ms = 0;
                g_key_rumble_ms = g_pad ? (g_unlocked ? 3200 : 3600) : 0;
                bool schedule = g_key_rumble_ms && !key_callback_queued;
                if (schedule) key_callback_queued = true;
                portEXIT_CRITICAL(&g_mux);
                if (schedule) btstack_run_loop_execute_on_main_thread(&key_callback);
                printf("NFC: %s\n", g_unlocked ? "解鎖" : "上鎖");
            } else {
                portENTER_CRITICAL(&g_mux);
                g_rumble_strength = 192;
                g_rumble_ms = (g_f1 & F_CONNECTED) ? 1000 : 0;
                portEXIT_CRITICAL(&g_mux);
                printf("NFC: 不是鑰匙卡\n");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}
#endif

/* ================= Wi-Fi 熱點＋手機儀表板 ================= */
#if WIFI_ENABLE
static const char DASH_HTML[] =
"<!DOCTYPE html><html lang='zh-Hant'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'><title>消防車儀表板</title><style>"
"body{margin:0;background:#14161a;color:#f3f1ee;font:16px/1.4 system-ui,sans-serif}"
"h1{margin:0;padding:14px 16px;background:#e8251a;font-size:22px}"
".g{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;padding:12px}"
".c{background:#22252b;border-radius:10px;padding:12px}.c b{display:block;font-size:26px}"
".c span{color:#a7adb4;font-size:13px}.bar{height:10px;background:#333;border-radius:5px;margin-top:6px}"
".bar i{display:block;height:100%;border-radius:5px;background:#ffb400}"
"#st{padding:0 16px 14px;color:#a7adb4;font-size:13px}</style></head><body>"
"<h1>PS5 履帶消防車 · 第 18 組</h1><div class='g' id='g'></div><div id='st'>連線中…</div><script>"
"const M=['手動','巡邏中','鎖定火源'],R=['—','錄製中','回放中'];"
"function card(t,v,s,p){return `<div class=c><span>${t}</span><b>${v}</b>`+(s?`<span>${s}</span>`:'')+"
"(p!=null?`<div class=bar><i style='width:${Math.max(0,Math.min(100,p))}%'></i></div>`:'')+'</div>'}"
"async function f(){try{const d=await (await fetch('/s')).json();const g=document.getElementById('g');"
"if(!d.ok){g.innerHTML=card('PIC','沒有資料','檢查 PIC → ESP32 的分壓線');}else{"
"g.innerHTML=card('手把',d.pad?'已連線':'未連線')+card('NFC',d.lock?'上鎖':'已解鎖','卡號 '+d.uid)"
"+card('火源',d.fi?'發現火源！':'無',`火焰感測 ${d.fl}`,100-d.fl/10.23)"
"+card('雲台',d.ag+'°',M[d.md]||'',(d.ag-30)/1.2)"
"+card('電池',(d.bat/1000).toFixed(1)+' V',d.bat<8800?'電量低':'正常',(d.bat-8000)/48)"
"+card('警笛',d.sr?'開':'關')+card('檔位',d.g)"
"+card('左右輸出',d.l+' / '+d.r,'%')+card('大燈',d.hl?'亮':'關','亮度 '+d.ldr,d.ldr/10.23)"
"+card('行車紀錄',R[d.rc]||'',d.rn+' 段');}"
"document.getElementById('st').textContent='更新於 '+new Date().toLocaleTimeString()+'（PIC 資料 '+d.age+' ms 前）';"
"}catch(e){document.getElementById('st').textContent='連不到車子';}}"
"setInterval(f,500);f();</script></body></html>";

static esp_err_t dash_root(httpd_req_t* req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, DASH_HTML, HTTPD_RESP_USE_STRLEN);
}

/* 把 "S ul=1 md=0 ..." 轉成 JSON */
static esp_err_t dash_status(httpd_req_t* req)
{
    char st[160], uid[sizeof(g_last_uid)], json[400], *tok, *save = NULL;
    int64_t age_us;
    int n;

    portENTER_CRITICAL(&g_mux);
    memcpy(st, g_status, sizeof(st));
    memcpy(uid, g_last_uid, sizeof(uid));
    age_us = esp_timer_get_time() - g_status_us;
    portEXIT_CRITICAL(&g_mux);

    n = snprintf(json, sizeof(json), "{\"ok\":%d,\"pad\":%d,\"lock\":%d,\"uid\":\"%s\",\"age\":%d",
                 (st[0] == 'S' && age_us < 3000000) ? 1 : 0, (g_f1 & F_CONNECTED) ? 1 : 0,
                 g_unlocked ? 0 : 1, uid, (int)(age_us / 1000));
    for (tok = strtok_r(st + 1, " ", &save); tok && n < (int)sizeof(json) - 24; tok = strtok_r(NULL, " ", &save)) {
        char* eq = strchr(tok, '=');
        if (!eq || eq == tok) continue;
        *eq = '\0';
        n += snprintf(json + n, sizeof(json) - n, ",\"%s\":%d", tok, atoi(eq + 1));
    }
    snprintf(json + n, sizeof(json) - n, "}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static void wifi_task(void* arg)
{
    esp_err_t e;
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(3000));        /* 讓藍牙先啟動 */

    e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    esp_netif_init();
    e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) printf("wifi: event loop 0x%x\n", e);
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init) != ESP_OK) { printf("wifi: 初始化失敗（記憶體不足？把 WIFI_ENABLE 改 0）\n"); vTaskDelete(NULL); }
    wifi_config_t ap = { 0 };
    strcpy((char*)ap.ap.ssid, AP_SSID);
    ap.ap.ssid_len = strlen(AP_SSID);
    strcpy((char*)ap.ap.password, AP_PASS);
    ap.ap.channel = 6;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    esp_wifi_start();

    httpd_handle_t srv = NULL;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&srv, &cfg) == ESP_OK) {
        static const httpd_uri_t u_root = { .uri = "/", .method = HTTP_GET, .handler = dash_root };
        static const httpd_uri_t u_stat = { .uri = "/s", .method = HTTP_GET, .handler = dash_status };
        httpd_register_uri_handler(srv, &u_root);
        httpd_register_uri_handler(srv, &u_stat);
        printf("wifi: 熱點 %s 已開，手機連上後開 http://192.168.4.1\n", AP_SSID);
    }
    vTaskDelete(NULL);
}
#endif

/* ================= Bluepad32 平台回呼 ================= */
static void my_platform_init(int argc, const char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);
    logi("firetruck: init\n");
    pic_uart_start();
#if NFC_ENABLE
    xTaskCreatePinnedToCore(nfc_task, "nfc", 4096, NULL, 3, NULL, 1);
#endif
#if WIFI_ENABLE
    xTaskCreatePinnedToCore(wifi_task, "wifi_ap", 6144, NULL, 3, NULL, 1);
#endif
}

static void my_platform_on_init_complete(void)
{
    logi("firetruck: 等待 PS5 手把（按住 Create 再按 PS 鍵配對）\n");
    uni_bt_start_scanning_and_autoconnect_unsafe();
    uni_bt_allow_incoming_connections(true);
    uni_bt_list_keys_unsafe();
}

static uni_error_t my_platform_on_device_discovered(bd_addr_t addr, const char* name, uint16_t cod, uint8_t rssi)
{
    ARG_UNUSED(addr);
    ARG_UNUSED(name);
    ARG_UNUSED(cod);
    ARG_UNUSED(rssi);
    return UNI_ERROR_SUCCESS;
}

static void my_platform_on_device_connected(uni_hid_device_t* d)
{
    logi("firetruck: 手把已連線 %p\n", d);
}

static void my_platform_on_device_disconnected(uni_hid_device_t* d)
{
    if (d == g_pad) {
        uni_bt_start_scanning_and_autoconnect_safe();   /* 手把斷了：重新開始找 */
        g_x = g_y = g_rx = 0;
        portENTER_CRITICAL(&g_mux);
        g_pad = NULL;
        g_f1 = 0;
        g_key_rumble_ms = g_rumble_ms = 0;
        g_key_rumble_until_us = 0;
        portEXIT_CRITICAL(&g_mux);
        g_f2 = 0;
    }
    logi("firetruck: 手把已斷線 %p\n", d);
}

static uni_error_t my_platform_on_device_ready(uni_hid_device_t* d)
{
    portENTER_CRITICAL(&g_mux);
    if (g_pad == NULL)
        g_pad = d;
    portEXIT_CRITICAL(&g_mux);
    uni_bt_stop_scanning_safe();         /* 已連上：停止藍牙掃描，讓 Wi-Fi 有時間用天線 */
    if (d->report_parser.set_lightbar_color != NULL)
        d->report_parser.set_lightbar_color(d, 0xA0, 0x00, 0xFF);   /* 紫：等刷卡 */
    if (d->report_parser.play_dual_rumble != NULL)
        d->report_parser.play_dual_rumble(d, 0, 150, 0x80, 0x80);
    logi("firetruck: 手把就緒\n");
    return UNI_ERROR_SUCCESS;
}

static void my_platform_on_controller_data(uni_hid_device_t* d, uni_controller_t* ctl)
{
    static uint32_t print_count = 0;
    uni_gamepad_t* gp;
    uint8_t f1, f2;

    if (d != g_pad || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD)
        return;
    gp = &ctl->gamepad;

    g_x  = scale_axis(gp->axis_x);
    g_y  = scale_axis(-gp->axis_y);         /* 往前推 = 正 */
    g_rx = scale_axis(gp->axis_rx);

    f1 = F_CONNECTED;
    if (gp->buttons & BUTTON_B)          f1 |= F_CIRCLE;    /* PS5：B = ○ */
    if (gp->buttons & BUTTON_A)          f1 |= F_CROSS;     /* A = × */
    if (gp->dpad & DPAD_LEFT_BIT)        f1 |= F_LEFT;
    if (gp->dpad & DPAD_RIGHT_BIT)       f1 |= F_RIGHT;
    if (gp->buttons & BUTTON_Y)          f1 |= F_TRIANGLE;  /* Y = △ */
    if (gp->buttons & BUTTON_SHOULDER_L) f1 |= F_L1;
    if (gp->buttons & BUTTON_SHOULDER_R) f1 |= F_R1;

    f2 = 0;
    if (gp->buttons & BUTTON_X)          f2 |= F2_SQUARE;   /* X = □ */
    if (gp->dpad & DPAD_UP_BIT)          f2 |= F2_UP;       /* 持續傳送，PIC 判斷手動噴水 */
    if (gp->dpad & DPAD_DOWN_BIT)        f2 |= F2_DOWN;
    if (gp->buttons & BUTTON_THUMB_R)    f2 |= F2_R3;
    g_f2 = f2;
    g_f1 = f1;

    int64_t now = esp_timer_get_time();
    uint16_t ms = 0;
    uint8_t strength = 192;
    portENTER_CRITICAL(&g_mux);
    if (!g_key_rumble_ms && now >= g_key_rumble_until_us) {
        ms = g_rumble_ms;
        strength = g_rumble_strength;
        g_rumble_ms = 0;
    }
    portEXIT_CRITICAL(&g_mux);
    if (ms && d->report_parser.play_dual_rumble != NULL) {
        d->report_parser.play_dual_rumble(d, 0, ms, strength, strength);
    }
    if (g_lb_req && d->report_parser.set_lightbar_color != NULL) {
        g_lb_req = 0;
        d->report_parser.set_lightbar_color(d, g_lb_r, g_lb_g, g_lb_b);
    }

    if (++print_count % 50 == 0)
        printf("x=%4d y=%4d rx=%4d f1=0x%02x f2=0x%02x %s\n", g_x, g_y, g_rx, g_f1, g_f2,
               g_unlocked ? "unlocked" : "LOCKED");
}

static const uni_property_t* my_platform_get_property(uni_property_idx_t idx)
{
    ARG_UNUSED(idx);
    return NULL;
}

static void my_platform_on_oob_event(uni_platform_oob_event_t event, void* data)
{
    ARG_UNUSED(event);
    ARG_UNUSED(data);
}

struct uni_platform* get_my_platform(void)
{
    static struct uni_platform plat = {
        .name = "firetruck",
        .init = my_platform_init,
        .on_init_complete = my_platform_on_init_complete,
        .on_device_discovered = my_platform_on_device_discovered,
        .on_device_connected = my_platform_on_device_connected,
        .on_device_disconnected = my_platform_on_device_disconnected,
        .on_device_ready = my_platform_on_device_ready,
        .on_oob_event = my_platform_on_oob_event,
        .on_controller_data = my_platform_on_controller_data,
        .get_property = my_platform_get_property,
    };
    return &plat;
}
