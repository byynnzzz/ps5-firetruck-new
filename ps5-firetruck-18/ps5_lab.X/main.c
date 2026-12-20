/*
 * ps5_lab — PS5 履帶消防車「控制台展示版」(PIC18F4520, XC8)
 *
 *   以三檔試車版為基礎。新增 LCD 狀態、光敏自動大燈、前方紅外線停車。
 *   桌上接線時關閉馬達和水泵的 3 V 支路。舊版 RB5 是輸出，燒錄新版後才接 OUT。
 *
 *   本版兩顆馬達各自反接一次（OUT1 ↔ OUT2、OUT3 ↔ OUT4），前進及倒車均用慢衰減。
 *   接線摘要（其餘詳見 AGENTS.md）
 *     ISD1820  : RC0 (15) → 1 kΩ → PLAYE，RE0 (8) → 另一顆 1 kΩ → REC（5 V 模組）
 *     SG90     : RC3 (18) 訊號（橘線），紅線 5V、棕線 GND
 *     警示燈   : RD7 RD6 (30 29) 紅色、RD5 RD4 (28 27) 藍色，各串 470Ω 到 GND
 *     大燈     : RD3 (22) → 330Ω → 白光 LED → GND，兩顆各用一顆 330Ω（暫時：直接推）
 *     蜂鳴器   : RB0 (33) 與 RB4 (37)，沿用舊版設定
 *     水泵控制 : RB1 (34) 經電阻驅動 2N2219
 *     前方避障 : 0870 OUT → RB5 (38)，低電位為有障礙
 *     火焰感測 : RA1/AN1 (3) ← 模組 AO，模組 VCC 5V（先用膠帶黏在伺服臂上）
 *     電池電壓 : RA2/AN2 (4) ← 電池＋ → 20kΩ → RA2 → 10kΩ → GND（8 節 12V 一定要用 1/3 分壓）
 *     光敏電阻 : 5V → GL5528 → RA5/AN4 (7) → 9.1kΩ 或 10kΩ → GND
 *     LCD1602  : I2C 背板 4 腳：GND、VCC 接 5V、SDA → RB2 (35)、SCL → RB3 (36)
 *                對比用背板後面的藍色可變電阻調（一字起子轉）
 *     GND      : PIC、ESP32、降壓板、電池全部共地
 *
 *   手把（要先刷 NFC 卡解鎖；ESP32 的 NFC 沒開時一連線就是解鎖）：
 *     △        警笛＋紅藍燈 開／關
 *     L1 / R1  降檔／升檔，嗶聲次數 = 檔位
 *     右搖桿左右  轉雲台；R3（按右搖桿）雲台回正，退出巡邏
 *     □        短按放開切換巡邏；長按 800 ms 自動尋火／中止，預設乾跑
 *     ↑        解鎖後按住手動噴水，啟動時播放一次錄音。放開停止噴水
 *     ↓        ISD1820 播放一次錄音，長按不重播
 *     ○        解鎖後先放開，再長按 1 秒錄音。放開停止，新錄音覆蓋舊內容
 *     × ← →    目前未配置，警示燈由 △、火警或斷線狀態控制
 *
 *   ESP32 → PIC 每 20 ms 一包 7 bytes：
 *     0xAA, x, y, rx, f1, f2, chk = x ^ y ^ rx ^ f1 ^ f2
 *     f1 : bit0 已連線, bit1 ○, bit2 ←, bit3 →, bit4 ×, bit5 △, bit6 L1, bit7 R1
 *     f2 : bit0 □, bit1 ↑, bit2 ↓, bit3 R3, bit4 已解鎖, bit5 刷卡事件
 *   PIC → ESP32：
 *     "!R 300\n"   手把震動 300 ms
 *     "!L r g b\n" 燈條顏色
 *     "S k=v ...\n" 每 0.5 秒的狀態（手機儀表板用）
 *     "AF ..." 自動尋火與火焰強度，"HOME ..." 返航誤差與學習值
 */
#pragma config OSC = INTIO67
#pragma config WDT = OFF
#pragma config PWRT = ON
#pragma config BOREN = ON
#pragma config PBADEN = OFF
#pragma config LVP = OFF
#pragma config CPD = OFF
#pragma config MCLRE = OFF
#pragma config CCP2MX = PORTC

#include <xc.h>
#include <stdint.h>
#define _XTAL_FREQ 4000000UL

/* ================= 功能開關（接上零件再改成 1） ================= */
#define USE_VOICE        1         // ISD1820 播放鍵 PLAYE
#ifndef USE_VOICE_REC
#define USE_VOICE_REC    USE_VOICE // RE0 獨立控制錄音，停用時第 8 腳留作輸入
#endif
#define USE_MOTOR        1         // 車體＋DRV8833 裝好後改成 1
#define USE_FLAME        1         // 火焰感測已接 = 1（沒接時腳位浮接會誤判）
#define USE_BATT         0         // 電池分壓已接 = 1（還沒接先 0，不然會亂報低電量）
#define USE_FRONT_IR     1         // RB5 接 0870 的 OUT，先燒錄再接線
#define USE_LDR          1         // 光敏電阻已接 = 1；0 = 關閉大燈
#define USE_LCD          1         // LCD1602 已接 = 1
#define BUZZER_ACTIVE    1         // 有源蜂鳴器（直接接電就會叫）= 1；無源蜂鳴器 = 0
#define USE_SONAR        1         // HC-SR04/05 超音波：Trig = 第 23 腳 RC4、Echo = 第 24 腳 RC5
#define BUZZER_LOWSIDE   1         // 1 = 蜂鳴器「+」接 5V、「−」接 33 腳和 37 腳（PIC 拉低＝響，比較大聲）

/* ================= 可調參數 ================= */
/* 自動尋火：預設乾跑，僅模擬自動流程的車體移動和出水。 */
#ifndef USE_AUTO_SEARCH
#define USE_AUTO_SEARCH 1
#endif
#ifndef USE_RAMP
#define USE_RAMP 1
#endif
#ifndef USE_SCAN
#define USE_SCAN USE_AUTO_SEARCH
#endif
#ifndef USE_HEAT
#define USE_HEAT USE_SCAN
#endif
#ifndef USE_HOME
#define USE_HOME USE_AUTO_SEARCH
#endif
#ifndef SONAR_FRONT
#define SONAR_FRONT 0
#endif
#ifndef USE_LEARN
#define USE_LEARN (USE_HOME && USE_SONAR && !SONAR_FRONT)
#endif
#ifndef AUTO_DRY_RUN
#define AUTO_DRY_RUN 1
#endif
#ifndef SELFTEST_TRIG
#define SELFTEST_TRIG 0
#endif
#ifndef LEARN_RESET
#define LEARN_RESET 0
#endif
#if (USE_AUTO_SEARCH && (!USE_SCAN || !USE_FLAME)) || (USE_HEAT && !USE_SCAN) || (USE_LEARN && (!USE_HOME || !USE_SONAR || SONAR_FRONT))
#error Invalid_auto_configuration
#endif

#define SCAN_SETTLE_MS 60u    /* TODO: 實測校正 */
#define TH_SUSPECT 40         /* TODO: 實測校正 */
#define TH_CONFIRM 350        /* TODO: 實測校正 */
#define TH_HYST 15            /* TODO: 實測校正 */
#define RAMP_STEP 8           /* TODO: 實測校正，每 20 ms */
#define RAMP_MIN 18           /* TODO: 實測校正，起步指令（馬達還有最低占空比補償） */
#define AUTO_LONGPRESS_MS 800u
#define AUTO_LINK_MS 80u      /* 自動模式通訊逾時，手動維持原來的 500 ms */
#define AUTO_MAX_MS 120000UL
#define CELL_CM 30            /* TODO: 實測校正，不得大於有效偵測半徑 */
#define SPEED_CM_PER_S 25     /* TODO: 實測校正 */
#define T_CELL_MS ((CELL_CM * 1000UL) / SPEED_CM_PER_S)
#define T_TURN90_MS 800       /* TODO: 實測校正 */
#define TURN_LEFT_SIGN 1      /* TODO: 實測校正 */
#define SERVO_LEFT_IS_PLUS 1  /* TODO: 實測校正 */
#define AUTO_SPEED 60         /* TODO: 實測校正 */
#define AUTO_GEAR 1           /* TODO: 實測校正，索引 1 即 G2 */
#define SPIRAL_LEGS 6
#define T_APPROACH_MS 600u    /* TODO: 實測校正 */
#define FRONT_STOP_CM 20      /* TODO: 實測校正 */
#define APPROACH_MAX_STEPS 12
#define ALIGN_MIN_DEG 8
#define AUTO_SPRAY_MS 2000u   /* TODO: 實測校正 */
#define VERIFY_WAIT_MS 1000u  /* TODO: 實測校正 */
#define SPRAY_MAX_TRIES 3
#define HOME_FACE_ORIGIN 1
#define HOME_ON_NOTFOUND 1
#define HOME_TURN_MIN_DEG 5
#define HOME_DIST_MIN_CM 10
#define SIDE_TURN_DEG 90      /* TODO: 實測校正，側牆在左側設 -90 */
#define WALL_MIN_CM 10        /* TODO: 實測校正 */
#define WALL_MAX_CM 250       /* TODO: 實測校正 */
#define SETTLE_MS 150u        /* TODO: 實測校正 */
#define ALIGN_SPAN_DEG 12
#define ALIGN_STEP_DEG 3
#define NUDGE_MIN_MS 40u      /* TODO: 實測校正 */
#define LEARN_DIV 4
#define HOME_TOL_CM 2
#define HOME_FIX_MAX 4
#define HOME_FIX_LIMIT_CM 30  /* TODO: 實測校正，拒絕過大殘差 */
#define CENTER_X_CELLS 2
#define CENTER_Y_CELLS 2
#define LB_MIN_MS 200u
#define EVENT_LB_MS 3000u
#if TH_HYST >= TH_SUSPECT || TH_SUSPECT >= TH_CONFIRM || AUTO_GEAR > 2 || (SIDE_TURN_DEG != 90 && SIDE_TURN_DEG != -90)
#error Check_auto_parameters
#endif

#define Y_INVERT         0
#define TURN_INVERT      0
#define MIN_PCT          25
#define SWITCH_BRAKE_MS  40
#define LINK_TIMEOUT_MS  500
#define STATUS_MS        500
#define LCD_MS           250

#define SERVO_CENTER_US  1456      // 90 度
#define SERVO_US_PER_DEG 10        // 每 1 度多少 us（SG90 約 10）
#define SERVO_FRAME_US   20000
#define ANG_MIN          30
#define ANG_MAX          150
#define ANG_SLEW         3         // 每 20 ms 最多轉幾度
#define SCAN_STEP        10        // 巡邏每一步幾度
#define SCAN_STEP_MS     90        // 每一步停多久（讓伺服到位再量）
#define AIM_LOST_MS      3000      // 火源消失多久後繼續巡邏

#define FLAME_LOW_IS_FIRE 1        // LM393 火焰模組：火越近 AO 越低 → 1
#define FLAME_TH         300       // ADC 門檻 (0~1023)，看 LCD 的 F 值再調
#define SPRAY_HOLD_MS    3000      // 火源消失後「噴水」再多開幾秒

#define BATT_LOW_MV      8800      // 8 顆鹼性電池每顆 1.1V
#define BATT_RUMBLE_MS   10000
#define LDR_ON_ADC       205       // < 1.0V 開大燈
#define LDR_OFF_ADC      307       // > 1.5V 關大燈

#define REC_TICK_MS      50        // 行車紀錄的時間單位
#if USE_LEARN && USE_AUTO_SEARCH
#define REC_MAX_SEG      82        // 248～255 留給校正值
#else
#define REC_MAX_SEG      85
#endif

/* ================= 封包旗標 ================= */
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
#define NFC_BEEP_MS 500
#define MIC_HOLD_MS 1000u          // 避免短按覆蓋舊錄音
#define MIC_LINK_MS 100u           // 收不到合法封包，取消錄音並等按鍵放開
#define VOICE_PULSE_MS 80u         // 只觸發播放，錄音長度由模組決定

/* ================= 腳位 ================= */
#define LED1        LATDbits.LATD7
#define LED2        LATDbits.LATD6
#define LED3        LATDbits.LATD5
#define LED4        LATDbits.LATD4
#define HEADLIGHT   LATDbits.LATD3
#define L_DIR       LATDbits.LATD0
#define R_DIR       LATDbits.LATD2
#define DRV_SLP     LATDbits.LATD1
#define VOICE_REC   LATEbits.LATE0         // 第 8 腳，錄音時保持高電位
#define VOICE_PLAY  LATCbits.LATC0         // 第 15 腳
#define SERVO_PIN   LATCbits.LATC3
#define SONAR_TRIG  LATCbits.LATC4         // 第 23 腳
#define SONAR_ECHO  PORTCbits.RC5          // 第 24 腳
#define BUZZER      LATBbits.LATB0
#define BUZZER2     LATBbits.LATB4         // 第 37 腳：和 33 腳一起拉低，分攤電流
#if BUZZER_LOWSIDE
#define BUZ_ON()    do { BUZZER = 0; BUZZER2 = 0; } while (0)
#define BUZ_OFF()   do { BUZZER = 1; BUZZER2 = 1; } while (0)
#define BUZ_TOG()   do { BUZZER ^= 1; BUZZER2 = BUZZER; } while (0)
#else
#define BUZ_ON()    do { BUZZER = 1; } while (0)
#define BUZ_OFF()   do { BUZZER = 0; } while (0)
#define BUZ_TOG()   do { BUZZER ^= 1; } while (0)
#endif
#define SPRAY       LATBbits.LATB1
#define FRONT_IR_ACTIVE (PORTBbits.RB5 == 0)  // 低電位有效

#define PWM_FULL    1023

/* 雲台模式 */
#define MODE_MAN    0
#define MODE_PATROL 1
#define MODE_AIM    2

/* 行車紀錄狀態 */
#define REC_IDLE    0
#define REC_ON      1
#define REC_PLAY    2

/* ↑ 手動噴水、↓ 播放語音分別判斷。開機、重新連線或解鎖後要先看到放開的封包。 */
enum { KEY_WAIT_RELEASE, KEY_READY, KEY_PENDING, KEY_HELD };
enum { PUMP_OFF, PUMP_MANUAL, PUMP_AUTO };

static uint8_t key_next(uint8_t state, uint8_t flags1, uint8_t flags2, uint8_t mask)
{
    if (!(flags1 & F_CONNECTED) || !(flags2 & F2_UNLOCK)) return KEY_WAIT_RELEASE;
    if (!(flags2 & mask)) return KEY_READY;
    if (state == KEY_READY) return KEY_PENDING;
    if (state == KEY_PENDING) return KEY_HELD;
    return state;
}

/* 只有火焰能啟動或延長自動噴水計時。手動放開時不加延遲。 */
static uint8_t fire_hold;
static uint8_t pump_mode(uint16_t now, uint8_t fire, uint8_t ctrl, uint8_t key)
{
    static uint16_t last_fire;
    if (fire) {
        last_fire = now;
        fire_hold = 1;
    } else if ((uint16_t)(now - last_fire) >= SPRAY_HOLD_MS) {
        fire_hold = 0;
    }
    if (fire_hold) return PUMP_AUTO;
    return (ctrl && key == KEY_HELD) ? PUMP_MANUAL : PUMP_OFF;
}

/* ================= ISR 與 main 共用 ================= */
static volatile uint16_t ms_ticks;
static volatile int8_t   rx_x, rx_y, rx_rx;
static volatile uint8_t  rx_f1, rx_f2, rx_new;
static volatile uint16_t rx_watchdog_ms, rx_bad, rx_good;
#if USE_LCD
/* 只記錄接收端觀察到的現象。開機尚未連上手把時不報斷線。 */
enum { LINK_WAIT, LINK_UP, LOST_BT, LOST_UART };
static volatile uint8_t link_diag, link_event;
#endif
static volatile uint8_t pump_key = KEY_WAIT_RELEASE;
#if USE_VOICE
static uint8_t voice_key = KEY_WAIT_RELEASE;
static volatile uint8_t voice_ms;
static volatile uint8_t voice_count;                    // 觸發次數，不代表已實際出聲
#endif
#if USE_VOICE_REC
static volatile uint8_t mic_key;   /* 開機等待放開，不接受已按住的 ○ */
static uint8_t mic_link;
static uint16_t mic_since;
#endif
static volatile uint16_t servo_us = SERVO_CENTER_US;
static volatile uint16_t tone_half_us;
static volatile uint8_t buz_starts; /* 計算蜂鳴器由靜音變為鳴叫的次數 */
static volatile uint16_t nfc_beep_ms;      /* 僅中斷使用，每毫秒倒數。 */
static volatile uint8_t nfc_beep_count;

/* 維持兩組 OUT 已交換的接線。前進使用 CCP 硬體 PWM。
 * 倒車時 RC2/RC1 固定 1，Timer0 每毫秒分配 RD0/RD2 的驅動與慢衰減時槽。
 * 兩側各自累加，主迴圈重送同一個指令不會重置相位。 */
#if USE_MOTOR
static volatile uint8_t rev_left, rev_right;
static volatile uint8_t acc_left, acc_right;
static void drive_off(void)
{
    rev_left = rev_right = 0;
    DRV_SLP = 0;
    LATCbits.LATC1 = LATCbits.LATC2 = 0;
    L_DIR = R_DIR = 0;
    CCP1CON = CCP2CON = 0;
    CCPR1L = CCPR2L = 0;
}
#endif

#if USE_VOICE
/* ↓ 與手動噴水共用 PLAYE。呼叫時須位於低優先中斷內或暫停該級中斷。 */
static inline void voice_trigger(void)
{
    if (voice_ms) return;
    VOICE_PLAY = 1;
    voice_ms = VOICE_PULSE_MS;
    voice_count++;
}
#endif

static void pump_output(uint8_t mode)
{
#if USE_VOICE_REC
    /* 火警或手動噴水優先。輸出回到低電位後才允許播放。 */
    if (mode != PUMP_OFF) {
        INTCONbits.GIEL = 0;
        VOICE_REC = 0;
        mic_key = KEY_WAIT_RELEASE;
        INTCONbits.GIEL = 1;
    }
#endif
#if USE_VOICE
    /* 只有手動啟動水泵才播。火警接管再交還時，水泵沒停就不重播。 */
    if (mode == PUMP_MANUAL && !SPRAY) {
        INTCONbits.GIEL = 0;
        voice_trigger();
        INTCONbits.GIEL = 1;
    }
#endif
    SPRAY = (mode != PUMP_OFF);
}

#if USE_AUTO_SEARCH
/* UART 收到一包有效接手指令就停，不等主迴圈的兩包濾波。 */
static volatile uint8_t auto_active_run, auto_cancel, auto_link;
static volatile uint8_t square_event;  /* 1 短按放開，2 持續按住 */
static uint8_t square_key;
static uint16_t square_ms;
/* 主程式更新 LCD 時，計時中斷仍會限制每次移動與出水的最長時間。 */
static volatile uint16_t pulse_left;
static volatile uint8_t pulse_done;
static void stop_outputs(void)
{
    SPRAY = 0;
#if USE_MOTOR
    drive_off();
#endif
}

static void cut_auto(void)
{
    auto_cancel = 1;
    stop_outputs();
}

static void auto_rx(void)
{
    uint8_t k = key_next(square_key, rx_f1, rx_f2, F2_SQUARE);
    if (k == KEY_WAIT_RELEASE) square_event = 0;
    if (k == KEY_READY && square_key == KEY_HELD && square_ms < AUTO_LONGPRESS_MS)
        square_event = 1;
    if (k != KEY_HELD && k != KEY_PENDING) square_ms = 0;
    square_key = k;
    auto_link = AUTO_LINK_MS;
    if (auto_active_run && (k == KEY_WAIT_RELEASE ||
        rx_x > 20 || rx_x < -20 || rx_y > 20 || rx_y < -20 ||
        rx_rx > 10 || rx_rx < -10 || (rx_f2 & F2_R3))) cut_auto();
}
static void auto_clock(void)
{
    if (pulse_left && --pulse_left == 0) {
        pulse_done = 1;
        stop_outputs();
    }
    if (auto_link && --auto_link == 0) {
        square_key = KEY_WAIT_RELEASE;
        square_event = 0;
        if (auto_active_run) cut_auto();
    }
    if (square_key == KEY_PENDING || square_key == KEY_HELD) {
        if (square_ms < AUTO_LONGPRESS_MS && ++square_ms == AUTO_LONGPRESS_MS) {
            square_event = 2;
            if (auto_active_run) cut_auto();
        }
    }
}
#endif

#if USE_SCAN
/* 以低優先 TX 中斷送文字，避免兩行監看資料阻塞轉向與煞停。 */
static volatile uint8_t tx_in, tx_out, tx_queue[256];
#endif

#if USE_VOICE_REC
/* 只在校驗通過的 UART 封包上啟動，避免斷訊前最後一次按下被當成長按。
 * 與舊版的行車紀錄完全分開，音訊由車上的 ISD1820 麥克風收錄。 */
static void mic_rx(uint8_t f1, uint8_t f2)
{
    mic_link = MIC_LINK_MS;
    if (!(f1 & F_CONNECTED) || !(f2 & F2_UNLOCK)) {
        mic_key = KEY_WAIT_RELEASE;
    } else if (!(f1 & F_CIRCLE)) {
        mic_key = KEY_READY;
    } else if ((f2 & (F2_UP | F2_DOWN | F2_SQUARE)) || SPRAY
#if USE_VOICE
               || voice_ms
#endif
#if USE_AUTO_SEARCH
               || auto_active_run
#endif
              ) {
        mic_key = KEY_WAIT_RELEASE;
    } else if (mic_key == KEY_READY) {
        mic_since = ms_ticks;
        mic_key = KEY_PENDING;
    } else if (mic_key == KEY_PENDING &&
               (uint16_t)(ms_ticks - mic_since) >= MIC_HOLD_MS) {
        mic_key = KEY_HELD;
    }
    VOICE_REC = (mic_key == KEY_HELD);
}
#endif

/* ================= 中斷 ================= */
/* Timer1 獨占高優先權。上升沿鎖定本幀寬度，下降沿先收訊號。 */
void __interrupt(high_priority) servo_isr(void)
{
    static uint16_t active_us;
    uint16_t reload;
    PIR1bits.TMR1IF = 0;
    if (SERVO_PIN) {
        SERVO_PIN = 0;
        reload = (uint16_t)(active_us - SERVO_FRAME_US);
    } else {
        active_us = servo_us;
        reload = (uint16_t)(0u - active_us);
        SERVO_PIN = 1;
    }
    TMR1H = (uint8_t)(reload >> 8);
    TMR1L = (uint8_t)reload;
}

void __interrupt(low_priority) isr(void)
{
    if (INTCONbits.TMR0IF) {                     /* Timer0：1 ms */
        TMR0L += 6;
        INTCONbits.TMR0IF = 0;
        ms_ticks++;
#if USE_VOICE_REC
        if (mic_link && --mic_link == 0) {
            VOICE_REC = 0;
            mic_key = KEY_WAIT_RELEASE;
        }
#endif
#if USE_AUTO_SEARCH
        auto_clock();
#endif
        if (rx_watchdog_ms && --rx_watchdog_ms == 0) {
#if USE_MOTOR
            drive_off();
#endif
#if USE_LCD
            if (link_diag != LINK_WAIT) link_event = link_diag = LOST_UART;
#endif
            pump_key = KEY_WAIT_RELEASE;
#if USE_VOICE
            voice_key = KEY_WAIT_RELEASE;
#endif
        }
#if USE_VOICE
        if (voice_ms && --voice_ms == 0) VOICE_PLAY = 0;
#endif
        if (nfc_beep_ms) nfc_beep_ms--;
#if USE_MOTOR
        /* 10 為倒車、11 為慢衰減。累加器最大 99+80，8 位元足夠。 */
        if (rev_left) {
            acc_left += rev_left;
            if (acc_left >= 100u) { acc_left -= 100u; L_DIR = 0; }
            else L_DIR = 1;
        }
        if (rev_right) {
            acc_right += rev_right;
            if (acc_right >= 100u) { acc_right -= 100u; R_DIR = 0; }
            else R_DIR = 1;
        }
#endif
    }

    if (PIR2bits.TMR3IF) {                       /* Timer3：蜂鳴器方波 */
        static uint8_t prev_sound;
        uint16_t t = nfc_beep_ms ? 500 : tone_half_us;
        if (t && !prev_sound) buz_starts++;
        prev_sound = (t != 0);
        PIR2bits.TMR3IF = 0;
        if (t) {
#if BUZZER_ACTIVE
            BUZ_ON();                            // 有源：給穩定電位，它自己會叫
#else
            BUZ_TOG();                           // 無源：要自己產生方波
#endif
        } else {
            BUZ_OFF();
            t = 1000;
        }
        t = (uint16_t)(0u - t);
        TMR3H = (uint8_t)(t >> 8);
        TMR3L = (uint8_t)t;
    }

#if USE_SCAN
    if (PIE1bits.TXIE && PIR1bits.TXIF) {
        if (tx_out == tx_in) PIE1bits.TXIE = 0;
        else { TXREG = tx_queue[tx_out]; tx_out++; }
    }
#endif
    if (PIR1bits.RCIF) {                         /* UART：組 7 bytes 封包 */
        static uint8_t idx = 0;
        static uint8_t buf[6];
        uint8_t c;
        if (RCSTAbits.OERR) { RCSTAbits.CREN = 0; RCSTAbits.CREN = 1; idx = 0; }
        c = RCREG;
        if (idx == 0) {
            if (c == 0xAA) idx = 1;
        } else {
            buf[idx - 1] = c;
            idx++;
            if (idx == 7) {
                idx = 0;
                if ((uint8_t)(buf[0] ^ buf[1] ^ buf[2] ^ buf[3] ^ buf[4]) == buf[5]) {
                    rx_x  = (int8_t)buf[0];
                    rx_y  = (int8_t)buf[1];
                    rx_rx = (int8_t)buf[2];
#if USE_VOICE_REC
                    mic_rx(buf[3],buf[4]);
#endif
                    /* ○ 已獨立處理，忽略 × ← →，不影響其他按鍵的連續兩包判定。 */
                    rx_f1 = buf[3] & (F_CONNECTED | F_TRIANGLE | F_L1 | F_R1);
                    /* 連續兩個有效封包確認刷卡邊緣，與搖桿、手把連線獨立。 */
                    static uint8_t prev_tap, stable_tap;
                    uint8_t tap = buf[4] & F2_NFC_TAP;
                    if (tap == prev_tap && tap != stable_tap) {
                        stable_tap = tap;
                        if (tap) { nfc_beep_ms = NFC_BEEP_MS; nfc_beep_count++; }
                    }
                    prev_tap = tap;
                    pump_key = key_next(pump_key, buf[3], buf[4], F2_UP);
#if USE_VOICE
                    uint8_t prev_voice = voice_key;
                    voice_key = key_next(voice_key, buf[3], buf[4], F2_DOWN);
                    if (prev_voice == KEY_PENDING && voice_key == KEY_HELD) voice_trigger();
#endif
                    /* 兩個方向鍵已獨立處理，不交給舊的行車錄製／回放。 */
                    rx_f2 = buf[4] & (uint8_t)~(F2_NFC_TAP | F2_UP | F2_DOWN);
#if USE_LCD
                    if (buf[3] & F_CONNECTED) link_diag = LINK_UP;
                    else if (link_diag == LINK_UP) link_event = link_diag = LOST_BT;
#endif
                    rx_watchdog_ms = LINK_TIMEOUT_MS;
#if USE_AUTO_SEARCH
                    auto_rx();
#endif
                    rx_new = 1;
                    rx_good++;
                } else {
                    rx_bad++;
                }
            }
        }
    }
}

/* ================= 初始化 ================= */
static void init(void)
{
    OSCCONbits.IRCF = 0b110;            // 4 MHz

    /* ADC：AN0~AN4 類比（RA0 RA1 RA2 RA3 RA5），RE0~RE2 數位 */
    ADCON1 = 0x0A;
    ADCON2 = 0b10101001;
    ADCON0 = 0x01;
    TRISA  = 0b00101111;

#if BUZZER_LOWSIDE
    LATB = 0x11;  TRISB = 0b11101100;   // RB0+RB4 蜂鳴器（高＝不響）、RB1 噴水、RB2 SDA、RB3 SCL
#else
    LATB = 0x00;  TRISB = 0b11101100;   // RB0 蜂鳴器、RB1 噴水、RB2 SDA、RB3 SCL（放開＝高）
#endif
    /* RB5 無論功能是否啟用都保留為輸入。未接時由 PORTB 弱上拉維持高電位。 */
    INTCON2bits.RBPU = 0;               // PORTB 內部上拉（I2C 備用上拉）
    LATD = 0x00;  TRISD = 0x00;         // SLP = 0：驅動板休眠
    LATE = 0x00;                         // 先關閉 REC，再將 RE0 設為輸出
#if USE_VOICE_REC
    TRISE = 0x06;                        // RE1、RE2 維持輸入
#else
    TRISE = 0x07;
#endif
    LATC = 0x00;  TRISC = 0b11100000;   // RC5 = 超音波 Echo 輸入

    /* 馬達 PWM：Timer2 3.9 kHz（USE_MOTOR = 0 時占空比一直是 0） */
    PR2 = 255;
    CCPR1L = 0;  CCP1CON = 0x0C;
    CCPR2L = 0;  CCP2CON = 0x0C;
    TMR2 = 0;
    T2CON = 0b00000100;

    /* Timer1：伺服；Timer3：蜂鳴器；1 us 一格 */
    T1CON = 0b10000001;
    PIR1bits.TMR1IF = 0;  PIE1bits.TMR1IE = 1;
    T3CON = 0b10000001;
    PIR2bits.TMR3IF = 0;  PIE2bits.TMR3IE = 1;

    /* UART 19200 */
    TXSTAbits.SYNC = 0;  TXSTAbits.BRGH = 1;  BAUDCONbits.BRG16 = 1;
    SPBRGH = 0;  SPBRG = 51;
    RCSTAbits.SPEN = 1;  TXSTAbits.TXEN = 1;  RCSTAbits.CREN = 1;
    PIR1bits.RCIF = 0;  PIE1bits.RCIE = 1;

    /* Timer0：1 ms */
    T0CON = 0xC1;  TMR0L = 6;
    INTCONbits.TMR0IF = 0;  INTCONbits.TMR0IE = 1;

    INTCON2bits.TMR0IP = 0;
    IPR1bits.RCIP = 0;
#if USE_SCAN
    IPR1bits.TXIP = 0;
#endif
    IPR2bits.TMR3IP = 0;
    IPR1bits.TMR1IP = 1;
    RCONbits.IPEN = 1;
    INTCONbits.GIEL = 1;
    INTCONbits.GIEH = 1;
}

/* ================= 小工具 ================= */
static uint16_t millis(void)
{
    uint16_t t;
    INTCONbits.GIEL = 0;  t = ms_ticks;  INTCONbits.GIEL = 1;
    return t;
}

#if USE_SONAR
/* 微秒計時：Timer0 每格 4 us（每 1 ms 中斷一次），16 位元會繞回，只拿來量 < 60 ms 的時間差 */
static uint16_t us_now(void)
{
    uint16_t m, frac;
    uint8_t l;
    INTCONbits.GIEL = 0;
    m = ms_ticks;
    l = TMR0L;
    if (INTCONbits.TMR0IF) { m++; frac = (uint16_t)l * 4u; }
    else                   { frac = (uint16_t)(uint8_t)(l - 6u) * 4u; }
    INTCONbits.GIEL = 1;
    return (uint16_t)(m * 1000u + frac);
}

/* 量一次距離，回傳公分；0 = 模組沒回應（檢查接線），999 = 超出範圍 */
static uint16_t sonar_cm(void)
{
    uint16_t t0;
    SONAR_TRIG = 1; __delay_us(12); SONAR_TRIG = 0;
    t0 = us_now();
    while (!SONAR_ECHO) { if ((uint16_t)(us_now() - t0) > 5000u) return 0; }
    t0 = us_now();
    while (SONAR_ECHO)  { if ((uint16_t)(us_now() - t0) > 25000u) return 999; }
    return (uint16_t)(us_now() - t0) / 58u;
}
#endif

static void uart_putc(char c)
{
#if USE_SCAN
    uint8_t next = (uint8_t)(tx_in+1u);
    while (next==tx_out) { /* 緩衝區已滿，等待 TX 中斷移出下一個字元 */ }
    tx_queue[tx_in] = (uint8_t)c;
    tx_in = next;
    PIE1bits.TXIE = 1;
#else
    while (!TXSTAbits.TRMT);
    TXREG = c;
#endif
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_put_int(int16_t v)
{
    char buf[7];
    uint8_t i = 0;
    if (v < 0) { uart_putc('-'); v = -v; }
    do { buf[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) uart_putc(buf[--i]);
}

static void uart_kv(const char *k, int16_t v)
{
    uart_putc(' ');
    uart_puts(k);
    uart_putc('=');
    uart_put_int(v);
}

static uint16_t adc_read(uint8_t ch)
{
    ADCON0 = (uint8_t)(((uint16_t)ch << 2) | 0x01u);
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO);
    return ((uint16_t)ADRESH << 8) | ADRESL;
}

static void pad_rumble(int16_t ms)
{
    uart_puts("!R ");
    uart_put_int(ms);
    uart_puts("\n");
}

/* 倒車雷達：0 靜音，1～3 間歇警示，4 停車長鳴。 */
static uint8_t reverse_level(uint16_t cm)
{
    if (cm == 0 || cm > 50) return 0;
    if (cm <= 5) return 4;
    if (cm <= 15) return 3;
    if (cm <= 30) return 2;
    return 1;
}

static uint8_t radar_pulse(uint8_t level, uint16_t now)
{
    static const uint16_t period[] = {0, 900, 480, 220, 160};
    static const int16_t duration[] = {0, 80, 110, 140, 260};
    static const uint8_t strength[] = {0, 75, 145, 215, 255};
    static uint16_t start;
    static uint8_t previous;
    if (!level) {
        previous = 0;
        return 0;
    }
    if (previous != level || (uint16_t)(now - start) >= period[level]) {
        start = now;
        previous = level;
        uart_puts("!R ");
        uart_put_int(duration[level]);
        uart_putc(' ');
        uart_put_int(strength[level]);
        uart_putc('\n');
    }
    return level == 4 || (uint16_t)(now - start) < 100;
}

static uint8_t lb_r = 1, lb_g = 1, lb_b = 1;
static void pad_lightbar(uint8_t r, uint8_t g, uint8_t b)
{
    if (r == lb_r && g == lb_g && b == lb_b) return;
    lb_r = r; lb_g = g; lb_b = b;
    uart_puts("!L ");
    uart_put_int(r); uart_putc(' ');
    uart_put_int(g); uart_putc(' ');
    uart_put_int(b); uart_puts("\n");
}

static void tone_set(uint16_t half_us)
{
    INTCONbits.GIEL = 0;  tone_half_us = half_us;  INTCONbits.GIEL = 1;
}

static void servo_set_deg(int16_t deg)
{
    uint16_t us;
    if (deg < ANG_MIN) deg = ANG_MIN;
    if (deg > ANG_MAX) deg = ANG_MAX;
    us = (uint16_t)((int16_t)SERVO_CENTER_US + (deg - 90) * SERVO_US_PER_DEG);
    /* 只有主程式寫入。角度不變時，完全不遮蔽伺服中斷。 */
    if (us != servo_us) {
        INTCONbits.GIEH = 0;
        servo_us = us;
        INTCONbits.GIEH = 1;
    }
}

static int16_t clamp100(int16_t v)
{
    if (v > 100) return 100;
    if (v < -100) return -100;
    return v;
}

static int8_t sign(int16_t v) { return (int8_t)((v > 0) - (v < 0)); }

static int16_t iabs(int16_t v) { return v < 0 ? -v : v; }

/* ================= EEPROM ================= */
static uint8_t ee_read(uint8_t a)
{
    EEADR = a;
    EECON1bits.EEPGD = 0;
    EECON1bits.CFGS = 0;
    EECON1bits.RD = 1;
    return EEDATA;
}

static void ee_write(uint8_t a, uint8_t d)
{
    EEADR = a;
    EEDATA = d;
    EECON1bits.EEPGD = 0;
    EECON1bits.CFGS = 0;
    EECON1bits.WREN = 1;
    INTCONbits.GIEL = 0;
    INTCONbits.GIEH = 0;
    EECON2 = 0x55;
    EECON2 = 0xAA;
    EECON1bits.WR = 1;
    INTCONbits.GIEH = 1;
    INTCONbits.GIEL = 1;
    while (EECON1bits.WR);             // 約 4 ms，期間中斷照常
    EECON1bits.WREN = 0;
}

/* ================= LCD1602（I2C 背板 PCF8574，軟體 I2C） =================
 *   背板 4 腳：GND、VCC(5V)、SDA → RB2 (35)、SCL → RB3 (36)
 *   用 TRIS 模擬開汲極：TRIS=0 拉低、TRIS=1 放開（背板上有上拉電阻，另外開 PORTB 內部上拉）
 *   PCF8574 腳位：P0=RS P1=RW P2=E P3=背光 P4~P7=D4~D7
 *   位址自動找：0x27（PCF8574）或 0x3F（PCF8574A），找到的位址會從 UART 印出 "LCD 0x27"
 */
#if USE_LCD
#define I2C_SDA_TRIS  TRISBbits.TRISB2
#define I2C_SCL_TRIS  TRISBbits.TRISB3
#define I2C_SDA_IN    PORTBbits.RB2
#define LCD_BL        0x08
#define LCD_EN        0x04
#define LCD_RSB       0x01

static uint8_t lcd_addr = 0;            // 0 = 沒找到 LCD

static void i2c_dly(void) { __delay_us(4); }

static void i2c_start(void)
{
    I2C_SDA_TRIS = 1; I2C_SCL_TRIS = 1; i2c_dly();
    I2C_SDA_TRIS = 0; i2c_dly();
    I2C_SCL_TRIS = 0;
}

static void i2c_stop(void)
{
    I2C_SDA_TRIS = 0; i2c_dly();
    I2C_SCL_TRIS = 1; i2c_dly();
    I2C_SDA_TRIS = 1; i2c_dly();
}

static uint8_t i2c_write(uint8_t b)     // 回傳 1 = 對方有 ACK
{
    uint8_t i, ack;
    for (i = 0; i < 8; i++) {
        I2C_SDA_TRIS = (b & 0x80) ? 1 : 0;
        b <<= 1;
        i2c_dly();
        I2C_SCL_TRIS = 1; i2c_dly();
        I2C_SCL_TRIS = 0;
    }
    I2C_SDA_TRIS = 1; i2c_dly();
    I2C_SCL_TRIS = 1; i2c_dly();
    ack = I2C_SDA_IN ? 0 : 1;
    I2C_SCL_TRIS = 0;
    return ack;
}

static uint8_t i2c_probe(uint8_t addr)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write((uint8_t)(addr << 1));
    i2c_stop();
    return ack;
}

/* 一次傳完一個 byte 的高低兩個 nibble（含 E 脈衝） */
static uint8_t lcd_send(uint8_t c, uint8_t rs)
{
    uint8_t hi = (uint8_t)((c & 0xF0) | LCD_BL | rs);
    uint8_t lo = (uint8_t)(((c << 4) & 0xF0) | LCD_BL | rs);
    uint8_t ack;
    if (!lcd_addr) return 0;
    i2c_start();
    ack=i2c_write((uint8_t)(lcd_addr << 1));
    ack &= i2c_write(hi | LCD_EN); ack &= i2c_write(hi);
    ack &= i2c_write(lo | LCD_EN); ack &= i2c_write(lo);
    i2c_stop();
    __delay_us(50);
    return ack;
}

static void lcd_nibble_raw(uint8_t n)   // 初始化用：只送高 4 位
{
    uint8_t v = (uint8_t)(((n << 4) & 0xF0) | LCD_BL);
    i2c_start();
    i2c_write((uint8_t)(lcd_addr << 1));
    i2c_write(v | LCD_EN); i2c_write(v);
    i2c_stop();
}

static void lcd_cmd(uint8_t c)
{
    lcd_send(c, 0);
    if (c < 4) __delay_ms(2);           // 清除、回原點要比較久
}

#if !USE_SCAN
static void lcd_data(uint8_t c) { lcd_send(c, LCD_RSB); }
#endif

static void lcd_init(void)
{
    static const uint8_t cand[] = { 0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                    0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E };
    uint8_t i;

    __delay_ms(50);
    lcd_addr = 0;
    for (i = 0; i < sizeof(cand); i++)
        if (i2c_probe(cand[i])) { lcd_addr = cand[i]; break; }

    if (!lcd_addr) { uart_puts("LCD not found\n"); return; }
    uart_puts("LCD 0x");
    uart_putc("0123456789ABCDEF"[lcd_addr >> 4]);
    uart_putc("0123456789ABCDEF"[lcd_addr & 0x0F]);
    uart_putc('\n');

    lcd_nibble_raw(0x03); __delay_ms(5);
    lcd_nibble_raw(0x03); __delay_us(200);
    lcd_nibble_raw(0x03); __delay_us(200);
    lcd_nibble_raw(0x02); __delay_us(200);
    lcd_cmd(0x28);                      // 4-bit、2 行、5x8
    lcd_cmd(0x0C);                      // 顯示開、游標關
    lcd_cmd(0x06);                      // 寫入後右移
    lcd_cmd(0x01);
}

static void lcd_line(uint8_t row, const char *s)
{
    uint8_t i;
    if (!lcd_addr) return;
#if USE_SCAN
    /* 掃描途中只寫入有變動的字元，縮短兩次伺服更新之間的等待。 */
    static char shown[2][16];
    uint8_t sequential = 0;
    for (i=0;i<16;i++) {
        char c = *s ? *s++ : ' ';
        if (shown[row][i]==c) { sequential=0; continue; }
        /* 未收到背板確認時不記成已顯示。下次更新重新定位這一格。 */
        if ((!sequential && !lcd_send((uint8_t)((row ? 0xC0 : 0x80) + i),0)) ||
            !lcd_send((uint8_t)c,LCD_RSB)) {
            shown[row][i]=0;
            return;
        }
        shown[row][i]=c;
        sequential=1;
    }
#else
    lcd_cmd(row ? 0xC0 : 0x80);
    for (i = 0; i < 16; i++) lcd_data((uint8_t)(*s ? *s++ : ' '));
#endif
}
#endif

/* 字串組裝：把 v 印成 w 格寬（右對齊，負號算一格） */
static void put_num(char *p, int16_t v, uint8_t w)
{
    char t[7];
    uint8_t n = 0, i;
    uint8_t neg = (v < 0);
    if (neg) v = -v;
    do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v && n < 5);
    if (neg) t[n++] = '-';
    for (i = 0; (uint8_t)(i + n) < w; i++) *p++ = ' ';
    while (n) *p++ = t[--n];
}

static char *put_str(char *p, const char *s)
{
    while (*s) *p++ = *s++;
    return p;
}

#if USE_LDR
/* 大燈只由光敏控制，連續三筆跨過門檻才切換。 */
static uint8_t update_lamp(uint16_t adc, uint8_t current)
{
    static uint8_t dark, count;
    if (dark ? (adc > LDR_OFF_ADC) : (adc < LDR_ON_ADC)) {
        if (++count >= 3) { dark ^= 1; count = 0; return dark; }
    } else count = 0;
    return current;
}
#endif

#if USE_FRONT_IR
/* 一偵測就阻擋前進。連續清空 100 ms 且搖桿回中才解除停車鎖。 */
static uint8_t front_guard(uint8_t hit, uint16_t now, uint8_t neutral,
                           int16_t *left, int16_t *right, uint8_t *hold)
{
    static uint16_t last_hit;
    static uint8_t blocked;
    if (hit) { last_hit = now; blocked = 1; }
    else if ((uint16_t)(now - last_hit) >= 100u) blocked = 0;
    if (!blocked && neutral) *hold = 0;
    if ((*left + *right > 0) && (blocked || *hold)) {
        *left = *right = 0;
        if (!*hold) { *hold = 1; pad_rumble(200); }
    }
    return blocked;
}
#endif

/* ================= 馬達（USE_MOTOR = 1 才會輸出） ================= */
#if USE_LCD
/* 斷線期間持續顯示。復連後保留八秒，計數超過 999 顯示 +++。 */
static void link_line(char *line,uint16_t now)
{
    static uint8_t last;
    static uint16_t since;
    uint8_t state, event;
    uint16_t bad;
    INTCONbits.GIEL=0;
    state=link_diag; event=link_event; link_event=0; bad=rx_bad;
    INTCONbits.GIEL=1;
    if (event || state>=LOST_BT) {
        last=event ? event : state;
        since=now;
    }
    if (!last) return;
    if ((uint16_t)(now-since)>=8000u) { last=0; return; }
    if (state==LINK_UP)
        put_str(line,last==LOST_UART ? "LAST UART ERR000" : "LAST BT   ERR000");
    else
        put_str(line,last==LOST_UART ? "UART LOST ERR000" : "BT LOST   ERR000");
    if (bad>999u) put_str(line+13,"+++");
    else {
        put_num(line+13,(int16_t)bad,3);
        if (line[13]==' ') line[13]='0';
        if (line[14]==' ') line[14]='0';
    }
}
#endif
/* 落地診斷只編入手動試車的乾跑版。讀取軟體指令，不代表電表或轉速計。 */
#define DRIVE_DIAG (USE_LCD && USE_MOTOR && USE_AUTO_SEARCH && AUTO_DRY_RUN)
#if DRIVE_DIAG
static uint8_t cmd_pct[2], peak_pct[2], trace_ir;
static char trace_move, trace_bz;
static uint16_t trace_at;
static uint8_t trace_active;

/* 每次推動各記一次。放開保留三秒，方向改變時重新統計。 */
static void trace_drive(uint16_t now, char direction, char sound, uint8_t ir)
{
    if (!direction) {
        trace_active=0;
        if ((uint16_t)(now-trace_at)>=3000u) trace_move=0;
        return;
    }
    if (!trace_active || direction!=trace_move) {
        peak_pct[0]=peak_pct[1]=trace_ir=0;
        trace_bz='0';
    }
    trace_active=1;
    trace_at=now;
    trace_move=direction;
    if (cmd_pct[0]>peak_pct[0]) peak_pct[0]=cmd_pct[0];
    if (cmd_pct[1]>peak_pct[1]) peak_pct[1]=cmd_pct[1];
    if (sound) trace_bz=sound;
    if (ir) trace_ir=1;
}
static void trace_line(char *line)
{
    /* 16 格保留左右各三位數，避免 100 蓋住分隔符號。 */
    put_str(line,"F100/100 B0 IR:0");
    line[0]=trace_move;
    put_num(line+1,peak_pct[0],3);
    put_num(line+5,peak_pct[1],3);
    line[10]=trace_bz;
    if (trace_ir) line[15]='1';
}
#endif

/* 沿用二檔對輕微左右偏移的修正。 */
#ifndef G2_STRAIGHT
#define G2_STRAIGHT DRIVE_DIAG
#endif
#if G2_STRAIGHT
static int16_t g2_steer(int16_t forward, int16_t turn_cmd)
{
    /* 前推時容許約 10 度的左右小偏移，橫推、後退和一般轉彎維持原輸入。 */
    if (forward>=40 && iabs(turn_cmd)*5<=forward) return 0;
    return turn_cmd;
}
#endif
/* DRV8833 兩方向在通電間隔都進入 11（慢衰減），停車使用 00。
 * 正向為 01 / 11，反向為 10 / 11。換向前仍由 ramp_step 保留空檔。
 * 計算放在臨界區外，只有輸出寄存器和共用的倒車狀態需要同步。 */
static void motor_set(uint8_t right, int16_t v, uint8_t slow_max)
{
#if USE_MOTOR
    uint16_t mag=(uint16_t)iabs(clamp100(v));
    uint8_t pct=mag ? (uint8_t)(MIN_PCT + mag*(uint16_t)(slow_max-MIN_PCT)/100u) : 0;
    uint16_t duty=0;
    if (v>0) duty=(uint16_t)(PWM_FULL-((uint32_t)pct*PWM_FULL/100u));
    INTCONbits.GIEL=0;
    if (!rx_watchdog_ms || !DRV_SLP) { v=0; pct=0; }
    if (!right) {
        if (!v) {
            rev_left=0;
            LATCbits.LATC2=0; CCP1CON=0; L_DIR=0; CCPR1L=0;
        } else if (v>0) {
            rev_left=0;
            L_DIR=1;
            CCPR1L=(uint8_t)(duty>>2);
            CCP1CON=(uint8_t)(0x0C | ((duty&3u)<<4));
        } else {
            if (!rev_left) {
                L_DIR=1; LATCbits.LATC2=1; CCP1CON=0; CCPR1L=0;
                acc_left=0;
            }
            rev_left=pct;
        }
    } else {
        if (!v) {
            rev_right=0;
            LATCbits.LATC1=0; CCP2CON=0; R_DIR=0; CCPR2L=0;
        } else if (v>0) {
            rev_right=0;
            R_DIR=1;
            CCPR2L=(uint8_t)(duty>>2);
            CCP2CON=(uint8_t)(0x0C | ((duty&3u)<<4));
        } else {
            if (!rev_right) {
                R_DIR=1; LATCbits.LATC1=1; CCP2CON=0; CCPR2L=0;
                acc_right=50;
            }
            rev_right=pct;
        }
    }
    INTCONbits.GIEL=1;
#if DRIVE_DIAG
    cmd_pct[right]=pct;
#endif
#else
    (void)right; (void)v; (void)slow_max;
#endif
}

#if USE_RAMP
/* 每側獨立記錄上次實際非零方向，反向或經過零點反向均須等煞車空檔。 */
static int16_t ramp_step(uint8_t side, int16_t v, uint16_t now)
{
    static int8_t out[2], dir[2];
    static uint16_t at[2], stopped[2];
    int8_t s = sign(v);
    int16_t m = iabs(out[side]);
    if (!s || (dir[side] && dir[side] != s)) {
        if (m) { out[side] = 0; stopped[side] = now; }
        if ((uint16_t)(now - stopped[side]) < SWITCH_BRAKE_MS) return 0;
        dir[side] = 0;
        if (!s) return 0;
        m = 0;
    }
    if (!m) m = RAMP_MIN;
    else if (iabs(v) <= m) m = iabs(v);
    else if ((uint16_t)(now - at[side]) >= 20u) m += RAMP_STEP;
    else return out[side];
    if (m > iabs(v)) m = iabs(v);
    if (m != iabs(out[side])) at[side] = now;
    dir[side] = s;
    out[side] = (int8_t)(s * m);
    return out[side];
}
#endif

#if USE_SCAN
/* 全掃 30°～150°，複掃 60°～120°。兩者共用取樣與中位數工作區。 */
#define SCAN_N       ((ANG_MAX - ANG_MIN) / SCAN_STEP + 1)
#define SCAN_CLOSE_N (60 / SCAN_STEP + 1)
#if SCAN_STEP < 1 || SCAN_STEP > 30 || (30 % SCAN_STEP) || ((ANG_MAX - ANG_MIN) % (2 * SCAN_STEP)) || ANG_MIN > 60 || ANG_MAX < 120
#error "Check scan limits and step"
#endif
static uint16_t bg, best_str;
static int16_t fire_ang = 90;
static uint16_t scan_val[SCAN_N], scan_sort[SCAN_N];
static uint16_t scan_at;
static uint8_t scan_i, scan_n, scan_settling;
#if USE_HEAT
static uint16_t heat_raw;
static uint8_t heat_fresh;
#endif

/* 取樣只在主迴圈進行。工作區前 n 筆已經排序。 */
static void scan_insert(uint8_t n, uint16_t v)
{
    while (n && scan_sort[n-1] > v) {
        scan_sort[n] = scan_sort[n-1];
        n--;
    }
    scan_sort[n] = v;
}

static uint16_t flame_median5(void)
{
    uint8_t i;
    for (i = 0; i < 5; i++) {
        if (i) __delay_ms(2);
        scan_insert(i, adc_read(1));
    }
#if USE_HEAT
    heat_raw = scan_sort[2];
    heat_fresh = 1;
#endif
    return scan_sort[2];
}

static uint16_t flame_strength(uint16_t raw)
{
#if FLAME_LOW_IS_FIRE
    return bg > raw ? bg - raw : 0;
#else
    return raw > bg ? raw - bg : 0;
#endif
}

static void scan_start(uint8_t narrow, int16_t *target)
{
    scan_n = narrow ? SCAN_CLOSE_N : SCAN_N;
    scan_i = scan_settling = 0;
    *target = narrow ? 60 : ANG_MIN;
}

/* 抵達目標角後才開始計時。整趟完成回傳 1，窄掃沿用上一趟全掃的背景。 */
static uint8_t scan_tick(uint16_t now, int16_t ang, int16_t *target)
{
    uint8_t i, peak = 0;
    if (scan_i >= scan_n) return 1;
    if (ang != *target) { scan_settling = 0; return 0; }
    if (!scan_settling) { scan_settling = 1; scan_at = now; return 0; }
    if ((uint16_t)(now - scan_at) < SCAN_SETTLE_MS) return 0;
    scan_settling = 0;
    scan_val[scan_i++] = flame_median5();
    if (scan_i < scan_n) { *target += SCAN_STEP; return 0; }

    if (scan_n == SCAN_N) {
        for (i = 0; i < scan_n; i++) scan_insert(i, scan_val[i]);
        bg = scan_sort[SCAN_N / 2];
    }
    best_str = 0;
    for (i = 0; i < scan_n; i++) {
        uint16_t v = flame_strength(scan_val[i]);
        if (v > best_str) { best_str = v; peak = i; }
    }
    fire_ang = 90;
    if (best_str) {
        fire_ang = (scan_n == SCAN_N ? ANG_MIN : 60) + peak * SCAN_STEP;
        if (peak && peak + 1 < scan_n) {
            int16_t left = (int16_t)flame_strength(scan_val[peak-1]);
            int16_t right = (int16_t)flame_strength(scan_val[peak+1]);
            int16_t den = left + right - 2 * (int16_t)best_str;
            if (den < 0) {
                /* 10 位元 ADC、步距不超過 30°，乘積不超過 30690。 */
                int16_t off = SCAN_STEP * (left - right) / (2 * den);
                if (off > SCAN_STEP / 2) off = SCAN_STEP / 2;
                if (off < -(SCAN_STEP / 2)) off = -(SCAN_STEP / 2);
                fire_ang += off;
            }
        }
    }
    return 1;
}

#if USE_HEAT
static const uint8_t HEAT_RGB[8][3] = {
    {0,0,255}, {0,128,255}, {0,255,255}, {0,255,0},
    {180,255,0}, {255,200,0}, {255,100,0}, {255,0,0}
};
static uint16_t heat_at;
static uint8_t heat_level, heat_lower, heat_sent = 255;

static void heat_reset(void)
{
    heat_sent = 255;
    heat_lower = 0;
    heat_fresh = 1;
}

static void heat_show(uint16_t now)
{
    if (heat_fresh) {
        uint16_t v = flame_strength(heat_raw);
        uint8_t level = v >= TH_CONFIRM ? 7 : (uint8_t)(v * 7u / TH_CONFIRM);
        heat_fresh = 0;
        /* 下降必須來自兩筆新樣本，不可在兩圈主迴圈重複計算同一筆。 */
        if (level >= heat_level || heat_sent == 255 || heat_lower) {
            heat_level = level;
            heat_lower = 0;
        } else heat_lower = 1;
    }
    if (heat_level != heat_sent && (uint16_t)(now - heat_at) >= LB_MIN_MS) {
        heat_at = now;
        heat_sent = heat_level;
        pad_lightbar(HEAT_RGB[heat_level][0], HEAT_RGB[heat_level][1], HEAT_RGB[heat_level][2]);
    }
}
#endif
#endif

#if USE_AUTO_SEARCH
static uint16_t speed_x10 = SPEED_CM_PER_S * 10, t90_left_ms = T_TURN90_MS, t90_right_ms = T_TURN90_MS;
static int16_t pos_x, pos_y, head;
static int16_t wrap360(int16_t a)
{
    while (a < 0) a += 360;
    while (a >= 360) a -= 360;
    return a;
}
static int16_t wrap180(int16_t a)
{
    a = wrap360(a);
    return a > 180 ? a - 360 : a;
}
static const uint8_t SIN_Q8[91] = {
    0,4,9,13,18,22,27,31,35,40,44,49,53,57,62,66,
    70,75,79,83,87,91,96,100,104,108,112,116,120,124,127,131,
    135,139,143,146,150,153,157,160,164,167,171,174,177,180,183,186,
    190,192,195,198,201,204,206,209,211,214,216,219,221,223,225,227,
    229,231,233,235,236,238,240,241,243,244,245,246,247,248,249,250,
    251,252,253,253,254,254,254,255,255,255,255,
};
static const uint8_t TAN_Q8[46] = {
    0,4,9,13,18,22,27,31,36,40,45,50,54,59,64,68,
    73,78,83,88,93,98,103,108,114,119,124,130,136,141,147,153,
    159,166,172,179,185,192,199,206,214,222,230,238,246,255,
};
static int16_t sin_q8(int16_t a)
{
    int16_t b;
    a = wrap360(a);
    b = a >= 180 ? a - 180 : a;
    if (b > 90) b = 180 - b;
    return a >= 180 ? -(int16_t)SIN_Q8[b] : SIN_Q8[b];
}
#define cos_q8(a) sin_q8((a)+90)

#if USE_HOME || SELFTEST_TRIG
static uint16_t isqrt32(uint32_t n)
{
    uint32_t v = 0, bit = 1UL << 30;
    while (bit) {
        if (n >= v + bit) { n -= v + bit; v = (v >> 1) + bit; }
        else v >>= 1;
        bit >>= 2;
    }
    return (uint16_t)v;
}
static uint16_t norm_cm(int16_t x, int16_t y)
{
    return isqrt32((uint32_t)((int32_t)x*x) + (uint32_t)((int32_t)y*y));
}
static int16_t atan2_deg(int16_t y, int16_t x)
{
    uint16_t ax = (uint16_t)iabs(x), ay = (uint16_t)iabs(y);
    uint16_t big = ax > ay ? ax : ay, small = ax > ay ? ay : ax;
    uint8_t lo=0, hi=45, m, ratio;
    int16_t a;
    if (!big) return head;
    ratio = (uint8_t)(((uint32_t)small * 255u + big/2u) / big);
    while (lo+1 < hi) {
        m = (uint8_t)((lo+hi)/2);
        if (TAN_Q8[m] <= ratio) lo = m; else hi = m;
    }
    a = ratio - TAN_Q8[lo] < TAN_Q8[hi] - ratio ? lo : hi;
    if (ay > ax) a = 90 - a;
    if (x < 0) a = 180 - a;
    return y < 0 ? wrap360(-a) : a;
}
#endif
static uint16_t drive_ms(uint16_t cm)
{
    if (cm == CELL_CM && speed_x10 == SPEED_CM_PER_S * 10) return (uint16_t)T_CELL_MS;
    return (uint16_t)(((uint32_t)cm*10000UL + speed_x10/2u)/speed_x10);
}
enum {
    AS_OFF, AS_START_SCAN1, AS_START_TURN, AS_START_SCAN2, AS_TURN90,
    AS_SCAN, AS_MOVE, AS_ALIGN, AS_APPROACH, AS_RESCAN, AS_SPRAY, AS_VERIFY,
    AS_DONE, AS_NOTFOUND, AS_FAIL, AS_HOME_TURN, AS_HOME_DRIVE, AS_HOME_FACE,
    AS_HOME_DONE, AS_CAL_BACK, AS_CAL_TURN, AS_CAL_SIDE, AS_CAL_RETURN,
    AS_CAL_BACK2, AS_GOTO_CENTER, AS_HOME_ALIGN_BACK, AS_HOME_FIX_X,
    AS_HOME_TURN_SIDE, AS_HOME_FIX_Y, AS_HOME_TURN_BACK, AS_ABORT
};
static uint8_t auto_state, phase, leg, cell_in_leg, station, spray_cnt, lost_cnt, approaches;
static uint8_t outcome, event_id, no_wall, auto_water, wait_neutral, wait_clear;
static int16_t auto_target, turn_deg;
static uint16_t mark, event_at, last_tick, move_at, move_ms, home_cm, previous_strength;
static uint32_t elapsed_total;
static int8_t motion;  /* 0 停、±1 平移、±2 旋轉 */
static uint8_t move_wait, moving, cooldown;
static uint16_t stopped_at;

static void limit_pulse(uint16_t duration)
{
    INTCONbits.GIEL = 0;
    pulse_done = 0;
    pulse_left = duration;
    INTCONbits.GIEL = 1;
}
static int16_t auto_l, auto_r;
static void auto_turn(int16_t deg, uint16_t now)
{
    if (!deg) return;
    uint16_t t90 = deg > 0 ? t90_left_ms : t90_right_ms;
    move_ms = (uint16_t)(((uint32_t)iabs(deg)*t90+45u)/90u);
    if (move_ms < NUDGE_MIN_MS) move_ms = NUDGE_MIN_MS;
    move_at = now;
    turn_deg = deg;
    motion = deg > 0 ? 2 : -2;
}

/* 動作結束或被截短時只積分一次。每一個方向的轉速獨立設定。 */
static uint16_t finish_move(uint16_t now)
{
    uint16_t dt = moving ? (uint16_t)(now-move_at) : 0;
    if (dt > move_ms) dt = move_ms;
    stop_outputs();
    limit_pulse(0);
    moving = 0;
    cooldown = 1;
    stopped_at = now;
    if (motion == 2 || motion == -2) {
        int16_t delta = turn_deg;
        if (dt < move_ms) delta = (int16_t)((int32_t)turn_deg*dt/move_ms);
        head = wrap360(head + delta);
    } else if (motion) {
        int16_t d = (int16_t)(((uint32_t)dt*speed_x10+5000UL)/10000UL);
        if (motion < 0) d = -d;
        pos_x += (int16_t)((int32_t)d*cos_q8(head)/255);
        pos_y += (int16_t)((int32_t)d*sin_q8(head)/255);
    }
    motion = 0;
    auto_l = auto_r = 0;
    return dt;
}
#if USE_LEARN
/* 牆面校正。距離為 cm，右轉為負，左轉為正。 */
#define WALL_POINTS (2 * ALIGN_SPAN_DEG / ALIGN_STEP_DEG + 1)
#define WALL_SAMPLE_LIMIT_MS 650u /* TODO: 實測校正。停穩後等不到新回音也要退出 */
#define WALL_EE 248u
#define WALL_MAGIC 0x5Au
#define WALL_V0 (SPEED_CM_PER_S * 10)
#if ALIGN_STEP_DEG < 1 || ALIGN_SPAN_DEG % ALIGN_STEP_DEG || WALL_POINTS < 5 || LEARN_DIV < 1
#error Invalid_wall_alignment_settings
#endif

static void learn_load(void)
{
    speed_x10 = WALL_V0;
    t90_left_ms = t90_right_ms = T_TURN90_MS;
#if LEARN_RESET
#if !AUTO_DRY_RUN
    if (ee_read(WALL_EE) == WALL_MAGIC) ee_write(WALL_EE, 0);
#endif
#else
    uint8_t i, check = WALL_MAGIC;
    uint16_t v[3];
    if (ee_read(WALL_EE) != WALL_MAGIC) return;
    for (i = 0; i < 3; ++i) {
        uint8_t lo = ee_read((uint8_t)(249 + 2*i));
        uint8_t hi = ee_read((uint8_t)(250 + 2*i));
        uint16_t base = i ? T_TURN90_MS : WALL_V0;
        check ^= lo ^ hi;
        v[i] = ((uint16_t)hi << 8) | lo;
        if (v[i] < base/2 || v[i] > base*2) return;
    }
    if (check == ee_read(255)) {
        speed_x10 = v[0];
        t90_left_ms = v[1];
        t90_right_ms = v[2];
    }
#endif
}

static void learn_save(void)
{
#if !AUTO_DRY_RUN && !LEARN_RESET
    /* 先清有效標記，最後才寫回；中途斷電時忽略不完整資料。 */
    uint8_t i, data[7], different = 0, check = WALL_MAGIC;
    for (i = 0; i < 3; ++i) {
        uint16_t value = !i ? speed_x10 : i == 1 ? t90_left_ms : t90_right_ms;
        data[2*i] = (uint8_t)value;
        data[2*i + 1] = (uint8_t)(value >> 8);
        check ^= data[2*i] ^ data[2*i+1];
    }
    data[6] = check;
    for (i = 0; i < 7; ++i)
        if (ee_read((uint8_t)(249 + i)) != data[i]) different = 1;
    if (different) {
        if (ee_read(WALL_EE) == WALL_MAGIC) ee_write(WALL_EE, 0);
        for (i = 0; i < 7; ++i)
            if (ee_read((uint8_t)(249 + i)) != data[i]) ee_write((uint8_t)(249 + i), data[i]);
    }
    if (ee_read(WALL_EE) != WALL_MAGIC) ee_write(WALL_EE, WALL_MAGIC);
#endif
}

#if !AUTO_DRY_RUN
/* 前進前後必須對同一面牆，距離增大才有意義。 */
static void learn_speed(int16_t delta_cm, uint16_t elapsed_ms)
{
    if (delta_cm <= 0 || !elapsed_ms) return;
    uint32_t measured = (uint32_t)delta_cm * 10000UL / elapsed_ms;
    if (measured > speed_x10 + speed_x10/2u || measured < (speed_x10+1u)/2u) return;
    int16_t next = (int16_t)speed_x10 + ((int16_t)measured - (int16_t)speed_x10) / LEARN_DIV;
    if (next < WALL_V0/2) next = WALL_V0/2;
    if (next > WALL_V0*2) next = WALL_V0*2;
    speed_x10 = (uint16_t)next;
}

static void learn_turn(int16_t cmd_deg, int16_t correction_deg)
{
    /* 例如右轉 −90° 後仍須 −6°，實際只轉 −84°，下次應延長右轉。 */
    int16_t actual = cmd_deg - correction_deg;
    if (!cmd_deg || !actual || ((cmd_deg < 0) != (actual < 0))) return;
    int16_t prev = (int16_t)(cmd_deg > 0 ? t90_left_ms : t90_right_ms);
    int16_t step = (int16_t)((int32_t)prev * correction_deg / actual / LEARN_DIV);
    int16_t cap = (int16_t)((int32_t)prev * 15 / 100);
    if (step < -cap) step = -cap;
    if (step > cap) step = cap;
    prev += step;
    if (prev < T_TURN90_MS/2) prev = T_TURN90_MS/2;
    if (prev > T_TURN90_MS*2) prev = T_TURN90_MS*2;
    if (cmd_deg > 0) t90_left_ms = (uint16_t)prev;
    else t90_right_ms = (uint16_t)prev;
}

#endif
/* 每次測距只吃新資料。回傳 0 等待、1 成功、2 無可用牆面。 */
static uint16_t wall_read, wall_started, wall_last, wall_lo, wall_hi;
static uint8_t wall_samples, wall_tries;

static void sonar_begin(uint16_t now)
{
    wall_started = now;
    wall_samples = wall_tries = 0;
    wall_read = 0;
}

static uint8_t sonar_median3(uint16_t now, uint16_t cm, uint8_t fresh)
{
    uint16_t elapsed = (uint16_t)(now - wall_started);
    if (elapsed >= SETTLE_MS + WALL_SAMPLE_LIMIT_MS) return 2;
    if (!fresh || elapsed < SETTLE_MS || (wall_tries && (uint16_t)(now - wall_last) < 60u)) return 0;
    wall_last = now;
    ++wall_tries;
    if (cm >= WALL_MIN_CM && cm <= WALL_MAX_CM && cm != 0 && cm != 999) {
        if (!wall_samples) wall_lo = cm;
        else if (wall_samples == 1) {
            if (cm < wall_lo) { wall_hi = wall_lo; wall_lo = cm; }
            else wall_hi = cm;
        } else {
            wall_read = cm < wall_lo ? wall_lo : cm > wall_hi ? wall_hi : cm;
            return 1;
        }
        ++wall_samples;
    }
    /* 容許一筆無效回音。 */
    return (wall_tries - wall_samples > 1) ? 2 : 0;
}

static uint16_t wall_cm, wall_dist[WALL_POINTS];
static int16_t wall_off;
static uint8_t wall_state, wall_index;
enum { WALL_START, WALL_SETTLE, WALL_SAMPLE, WALL_RESTORE };

static void wall_start(void)
{
    wall_state = WALL_START;
    wall_index = 0;
    wall_off = 0;
    wall_cm = 0;
}

static uint8_t wall_peak(void)
{
    uint8_t i, valid = 0, peak = 0;
    for (i = 0; i < WALL_POINTS; ++i) {
        if (!wall_dist[i]) continue;
        /* 距離整數化常導致平頂，等距時優先選接近原朝向的點。 */
        if (!valid || wall_dist[i] < wall_dist[peak] ||
            (wall_dist[i] == wall_dist[peak] &&
             iabs((int16_t)i - WALL_POINTS/2) < iabs((int16_t)peak - WALL_POINTS/2))) peak = i;
        ++valid;
    }
    if (valid < 5) return 0;
    wall_off = (int16_t)peak * ALIGN_STEP_DEG - ALIGN_SPAN_DEG;
    if (peak && peak + 1 < WALL_POINTS && wall_dist[peak-1] && wall_dist[peak+1]) {
        int16_t l = (int16_t)wall_dist[peak-1], r = (int16_t)wall_dist[peak+1];
        int16_t den = l + r - 2*(int16_t)wall_dist[peak];
        if (den > 0) wall_off += (l-r)*ALIGN_STEP_DEG / (2*den);
    }
    return 1;
}

static uint8_t wall_tick(uint16_t now, uint16_t dist_cm, uint8_t fresh)
{
    /* 外層只在轉向完成後呼叫，從停車當下才開始計算穩定時間。 */
    if (wall_state == WALL_START) {
        wall_state = WALL_SETTLE;
        auto_turn(-ALIGN_SPAN_DEG, now);
        return 0;
    }
    if (wall_state == WALL_RESTORE) return 2;
    if (wall_state == WALL_SETTLE) {
        sonar_begin(now);
        wall_state = WALL_SAMPLE;
        return 0;
    }
    uint8_t result = sonar_median3(now, dist_cm, fresh);
    if (!result) return 0;
    if (wall_index == WALL_POINTS) { wall_cm = wall_read; return result; }
    wall_dist[wall_index++] = wall_read;
    wall_state = WALL_SETTLE;
    if (wall_index < WALL_POINTS) {
        auto_turn(ALIGN_STEP_DEG, now);
    } else {
        if (!wall_peak()) wall_state = WALL_RESTORE;
        if (wall_off != ALIGN_SPAN_DEG) auto_turn(wall_off - ALIGN_SPAN_DEG, now);
    }
    return 0;
}
#endif
#if USE_LEARN
static uint8_t have_walls, fix_count;
static int16_t back0, side0, ex0, ey0, ex1, ey1, wall_cmd;
static int16_t side_sign(void) { return SIDE_TURN_DEG > 0 ? 1 : -1; }
#if !AUTO_DRY_RUN
static uint16_t before_cm, measured_ms;
static uint8_t which_wall(void)
{
    if (!have_walls) return 0;
    if (iabs(wrap180(head)) <= 5) return 1;
    return iabs(wrap180(head-SIDE_TURN_DEG)) <= 5 ? 2 : 0;
}
#endif
#endif

static void auto_enter(uint8_t next)
{
    auto_state = next;
    phase = 0;
}
static void auto_scan(uint8_t next)
{
    auto_enter(next);
    scan_start(next == AS_RESCAN, &auto_target);
}
static void auto_drive(int8_t dir, uint16_t ms, uint16_t now)
{
    if (!ms) return;
    motion = dir;
    move_at = now;
    move_ms = ms < NUDGE_MIN_MS ? NUDGE_MIN_MS : ms;
#if USE_LEARN && !AUTO_DRY_RUN
    before_cm = 0;
    if (dir > 0 && which_wall() && (auto_state <= AS_APPROACH || auto_state == AS_GOTO_CENTER) && ms >= T_APPROACH_MS) {
        /* 必須在停車狀態量測，不能拿上一幀的回音當起點。 */
        move_wait = 1;
        sonar_begin(now);
    }
#endif
}

static void auto_end(uint8_t result, uint16_t now)
{
    stop_outputs();
    limit_pulse(0);
    if (motion && !move_wait) finish_move(now);
    motion = move_wait = auto_water = 0;
    auto_l = auto_r = 0;
    auto_target = 90;
    auto_state = AS_OFF;
    /* 回到手動前必須回中、放開噴水；舊火焰訊號不可再次打開水泵。 */
    wait_neutral = wait_clear = 1;
    INTCONbits.GIEL = 0;
    auto_active_run = 0;
    pump_key = KEY_WAIT_RELEASE;
    square_event = 0;
    INTCONbits.GIEL = 1;
    event_id = result;
    event_at = now;
    pad_rumble(result==AS_ABORT ? 120 : result==AS_FAIL ? 900 :
               result==AS_NOTFOUND ? 280 : 600);
}

static void auto_begin(uint16_t now)
{
    /* 啟動前重查最新一包，避免讀完搖桿後才收到上鎖或接手訊號。 */
    INTCONbits.GIEL = 0;
    if (!auto_link || !(rx_f1 & F_CONNECTED) || !(rx_f2 & F2_UNLOCK) ||
        rx_x || rx_y || rx_rx > 10 || rx_rx < -10 || (rx_f2 & F2_R3) || pump_key != KEY_READY) {
        INTCONbits.GIEL = 1;
        return;
    }
    stop_outputs();
    auto_cancel = pulse_done = 0;
    pulse_left = 0;
    auto_active_run = 1;
    pump_key = KEY_WAIT_RELEASE;
    INTCONbits.GIEL = 1;
    moving = cooldown = 0;
    leg = cell_in_leg = station = spray_cnt = lost_cnt = approaches = 0;
    pos_x = pos_y = head = 0;
    home_cm = event_id = outcome = no_wall = 0;
    motion = move_wait = auto_water = 0;
    elapsed_total = 0;
    last_tick = now;
    auto_target = 90;
    best_str = 0;
    fire_ang = 90;
#if USE_LEARN
    have_walls = 0;
    wall_start();
    auto_enter(AS_CAL_BACK);
#else
    auto_scan(AS_START_SCAN1);
#endif
}

static void auto_home(uint8_t why, uint16_t now)
{
    outcome = why;
    auto_target = 90;
#if USE_HOME
    if (why == AS_DONE || HOME_ON_NOTFOUND) {
        home_cm = norm_cm(pos_x,pos_y);
        if (home_cm >= HOME_DIST_MIN_CM) {
            int16_t turn = wrap180(atan2_deg(-pos_y,-pos_x) - head);
            /* 異常的位置估算不可造成超長的單步移動。 */
            if (home_cm > (uint32_t)speed_x10*60000UL/10000UL) { auto_end(AS_FAIL,now); return; }
            auto_enter(AS_HOME_TURN);
            if (iabs(turn) >= HOME_TURN_MIN_DEG) auto_turn(turn, now);
        } else auto_enter(AS_HOME_DRIVE);
        return;
    }
#endif
    auto_end(why,now);
}

#if USE_HOME
static void home_done(uint16_t now)
{
    auto_end(outcome == AS_NOTFOUND ? AS_NOTFOUND : AS_HOME_DONE, now);
    uart_puts("HOME");
    uart_kv("dry",AUTO_DRY_RUN);
#if USE_LEARN
    if (have_walls && !no_wall) {
        uart_kv("e0",(int16_t)norm_cm(ex0,ey0));
        uart_kv("e1",(int16_t)norm_cm(ex1,ey1));
        learn_save();
    } else
#endif
    { uart_kv("e0",-1); uart_kv("e1",-1); }
    uart_kv("sv",(int16_t)speed_x10);
    uart_kv("tl",(int16_t)t90_left_ms);
    uart_kv("tr",(int16_t)t90_right_ms);
    uart_putc('\n');
}
#endif

#if USE_LEARN
/* 所有對牆動作都在運動結束後才取樣。量不到就退回純航位推算。 */
static void wall_flow(uint16_t now, uint16_t cm, uint8_t fresh)
{
    uint8_t result, side;
    int16_t error;
    if (auto_state == AS_GOTO_CENTER) {
        switch (phase++) {
        case 0: auto_drive(1, drive_ms(CELL_CM*CENTER_X_CELLS),now); break;
        case 1: auto_turn(SIDE_TURN_DEG,now); break;
        case 2: auto_drive(1, drive_ms(CELL_CM*CENTER_Y_CELLS),now); break;
        case 3: auto_turn(-SIDE_TURN_DEG,now); break;
        default: auto_scan(AS_START_SCAN1); break;
        }
        return;
    }
    if (auto_state == AS_CAL_TURN || auto_state == AS_CAL_RETURN) {
        wall_start();
        auto_enter(auto_state == AS_CAL_TURN ? AS_CAL_SIDE : AS_CAL_BACK2);
        return;
    }
    if (auto_state == AS_HOME_FIX_X || auto_state == AS_HOME_FIX_Y) {
        side = auto_state == AS_HOME_FIX_Y;
        if (phase == 1) { sonar_begin(now); phase = 2; return; }
        if (phase == 2) {
            result = sonar_median3(now,cm,fresh);
            if (!result) return;
            if (result == 2) { no_wall = 1; home_done(now); return; }
            wall_cm = wall_read;
        }
        error = (int16_t)wall_cm - (side ? side0 : back0);
        if (iabs(error) > HOME_FIX_LIMIT_CM) { no_wall = 1; home_done(now); return; }
        if (!fix_count) { if (side) ey0 = error; else ex0 = error; }
        if (side) { ey1 = error; pos_y = side_sign()*error; }
        else { ex1 = error; pos_x = error; }
        if (iabs(error) > HOME_TOL_CM && fix_count < HOME_FIX_MAX) {
            fix_count++;
            phase = 1;
            auto_drive(error > 0 ? -1 : 1, drive_ms((uint16_t)iabs(error)), now);
        } else {
            wall_cmd = side ? -SIDE_TURN_DEG : SIDE_TURN_DEG;
            auto_turn(wall_cmd,now);
            auto_enter(side ? AS_HOME_TURN_BACK : AS_HOME_TURN_SIDE);
            wall_start();
        }
        return;
    }
    result = wall_tick(now,cm,fresh);
    if (!result) return;
    if (result == 2) {
        no_wall = 1;
        if (auto_state >= AS_HOME_ALIGN_BACK) { home_done(now); return; }
        auto_turn(wrap180(-head),now);
        auto_scan(AS_START_SCAN1);
        return;
    }
    side = auto_state == AS_CAL_SIDE || auto_state == AS_HOME_TURN_SIDE;
    head = side ? wrap360(SIDE_TURN_DEG) : 0;
#if !AUTO_DRY_RUN
    if (auto_state != AS_CAL_BACK && iabs(wall_cmd) >= 45) learn_turn(wall_cmd,wall_off);
#endif
    switch (auto_state) {
    case AS_CAL_BACK:
        back0 = (int16_t)wall_cm;
        wall_cmd = SIDE_TURN_DEG;
        auto_turn(wall_cmd,now);
        auto_enter(AS_CAL_TURN);
        break;
    case AS_CAL_SIDE:
        side0 = (int16_t)wall_cm;
        wall_cmd = -SIDE_TURN_DEG;
        auto_turn(wall_cmd,now);
        auto_enter(AS_CAL_RETURN);
        break;
    case AS_CAL_BACK2:
        have_walls = 1;
        auto_enter(AS_GOTO_CENTER);
        break;
    case AS_HOME_TURN_BACK:
        home_done(now);
        break;
    default:
        fix_count = 0;
        auto_enter(side ? AS_HOME_FIX_Y : AS_HOME_FIX_X);
        break;
    }
}
#endif

/* 動作與量測分時進行。回傳前先產生本圈輸出，停止時不沿用上一次方向。 */
static void motion_tick(uint16_t now, uint16_t cm, uint8_t fresh, uint8_t ir)
{
#if USE_LEARN && !AUTO_DRY_RUN
    if (move_wait) {
        uint8_t v = sonar_median3(now,cm,fresh);
        if (!v) return;
        if (move_wait == 1) {
            before_cm = v == 1 ? wall_read : 0;
            move_at = now;
        } else if (v == 1) learn_speed((int16_t)wall_read-(int16_t)before_cm,measured_ms);
        move_wait = 0;
        if (!motion) return;
    }
#endif
    (void)fresh;
    /* 啟動時間從真正發出第一個指令計算，短轉向不能被上一圈的 LCD 更新吃掉。 */
    if (!moving) {
        if (cooldown && (uint16_t)(now-stopped_at) < SWITCH_BRAKE_MS) return;
        cooldown = 0;
        moving = 1;
        move_at = now;
        limit_pulse(move_ms);
    }
    if (pulse_done || (uint16_t)(now - move_at) >= move_ms) {
#if USE_LEARN && !AUTO_DRY_RUN
        uint8_t measure = motion == 1 && before_cm;
        measured_ms = finish_move(now);
        if (measure) { move_wait = 2; sonar_begin(now); }
#else
        finish_move(now);
#endif
        return;
    }
    if (motion == 1) {
        uint8_t blocked = ir;
#if SONAR_FRONT
        if (!cm || cm == 999) { auto_end(AS_FAIL,now); return; }
        if (cm < FRONT_STOP_CM) blocked = 1;
#endif
        if (blocked) {
            if (auto_state != AS_APPROACH) { auto_end(AS_FAIL,now); return; }
            finish_move(now);   /* 停在障礙物前，再次掃描；不繞過障礙 */
            return;
        }
    }
#if !SONAR_FRONT
    if (motion == -1 && (cm < 8 || cm == 999)) { auto_end(AS_FAIL,now); return; }
#endif
    if (iabs(motion)==2) {
        auto_r = motion>0 ? TURN_LEFT_SIGN*AUTO_SPEED : -TURN_LEFT_SIGN*AUTO_SPEED;
        auto_l = -auto_r;
    } else auto_l = auto_r = motion>0 ? AUTO_SPEED : -AUTO_SPEED;
}

static void next_cell(uint16_t now)
{
    if (leg >= SPIRAL_LEGS) { auto_home(AS_NOTFOUND,now); return; }
    auto_enter(AS_MOVE);
    auto_target = 90;
    auto_drive(1,drive_ms(CELL_CM),now);
}
static void auto_tick(uint16_t now, int16_t ang, uint16_t cm, uint8_t fresh, uint8_t ir)
{
    int16_t rel;
    auto_l = auto_r = 0;
    elapsed_total += (uint16_t)(now-last_tick);
    last_tick = now;
    if (auto_cancel) { auto_end(AS_ABORT,now); return; }
    if (elapsed_total >= AUTO_MAX_MS) { auto_end(AS_NOTFOUND,now); return; }
    if (motion || move_wait) { motion_tick(now,cm,fresh,ir); return; }
#if USE_LEARN
    if (auto_state >= AS_CAL_BACK && auto_state <= AS_HOME_TURN_BACK) {
        wall_flow(now,cm,fresh);
        return;
    }
#endif
    switch (auto_state) {
    case AS_START_TURN:
        if (phase) next_cell(now);
        else auto_scan(AS_START_SCAN2);
        break;
    case AS_MOVE:
        station++;
        if (++cell_in_leg >= leg/2 + 1) {
            cell_in_leg = 0;
            if (++leg < SPIRAL_LEGS) {
                auto_enter(AS_TURN90);
                auto_turn(90,now);
                break;
            }
        }
        auto_scan(AS_SCAN);
        break;
    case AS_TURN90: auto_scan(AS_SCAN); break;
    case AS_START_SCAN1: case AS_START_SCAN2: case AS_SCAN: case AS_RESCAN:
#if USE_LEARN && !AUTO_DRY_RUN
        if (auto_state != AS_RESCAN && phase < 2 && which_wall()) {
            if (!phase) { sonar_begin(now); phase = 1; }
            else {
                uint8_t ok = sonar_median3(now,cm,fresh);
                if (ok) phase = 2;
                if (ok==1) {
                    int16_t diff = which_wall()==1 ? (int16_t)wall_read-back0-pos_x :
                        side_sign()*((int16_t)wall_read-side0)-pos_y;
                    if (iabs(diff)<=HOME_FIX_LIMIT_CM) {
                        if (which_wall()==1) pos_x += diff*3/4; else pos_y += diff*3/4;
                    }
                }
            }
        }
#endif
        if (!scan_tick(now,ang,&auto_target)) break;
        if (auto_state==AS_RESCAN) {
            if (best_str >= TH_CONFIRM) { auto_target = fire_ang; auto_enter(AS_SPRAY); break; }
            if (best_str <= previous_strength || best_str < TH_SUSPECT-TH_HYST) {
                if (++lost_cnt >= 2) { auto_scan(AS_SCAN); break; }
                auto_scan(AS_RESCAN);
                break;
            }
            lost_cnt = 0;
        } else {
            if (best_str < TH_SUSPECT) {
                if (auto_state==AS_START_SCAN1) {
                    auto_target = 90;
                    auto_turn(180,now);
                    auto_enter(AS_START_TURN);
                } else if (auto_state==AS_START_SCAN2) {
                    /* 後方也無目標，轉回起始朝向才走第一格，避免朝後牆展開。 */
                    auto_target = 90;
                    auto_enter(AS_START_TURN);
                    phase = 1;
                    auto_turn(wrap180(-head),now);
                } else next_cell(now);
                break;
            }
            lost_cnt = 0;
        }
        previous_strength = best_str;
        rel = fire_ang-90;
#if !SERVO_LEFT_IS_PLUS
        rel = -rel;
#endif
        auto_target = 90;
        auto_enter(AS_ALIGN);
        if (iabs(rel) >= ALIGN_MIN_DEG) auto_turn(rel,now);
        else auto_target = fire_ang;
        break;
    case AS_ALIGN:
        if (ang != auto_target) break;
        if (best_str >= TH_CONFIRM) auto_enter(AS_SPRAY);
        else if (approaches >= APPROACH_MAX_STEPS) auto_end(AS_FAIL,now);
        else {
            approaches++;
            auto_enter(AS_APPROACH);
            auto_drive(1,T_APPROACH_MS,now);
        }
        break;
    case AS_APPROACH: auto_scan(AS_RESCAN); break;
    case AS_SPRAY:
        if (ang != auto_target) break;
        if (!phase) { phase=1; mark=now; }
        else if (phase==1 && (uint16_t)(now-mark)>=SCAN_SETTLE_MS) {
            phase=2; auto_water=1; mark=now; spray_cnt++;
            limit_pulse(AUTO_SPRAY_MS);
        } else if (phase==2 && (pulse_done || (uint16_t)(now-mark)>=AUTO_SPRAY_MS)) {
            auto_water=0; SPRAY=0; limit_pulse(0); mark=now; auto_enter(AS_VERIFY);
        }
        break;
    case AS_VERIFY:
        if ((uint16_t)(now-mark) < VERIFY_WAIT_MS) break;
        best_str = flame_strength(flame_median5());
        if (best_str < TH_SUSPECT) auto_home(AS_DONE,now);
        else if (spray_cnt >= SPRAY_MAX_TRIES) auto_end(AS_FAIL,now);
        else auto_enter(AS_SPRAY);
        break;
#if USE_HOME
    case AS_HOME_TURN:
        auto_enter(AS_HOME_DRIVE);
        auto_drive(1,drive_ms(home_cm),now);
        break;
    case AS_HOME_DRIVE:
#if USE_LEARN
        if (have_walls) {
            wall_cmd = wrap180(-head);
            auto_turn(wall_cmd,now);
            auto_enter(AS_HOME_ALIGN_BACK);
            wall_start();
            break;
        }
#endif
        auto_enter(AS_HOME_FACE);
        if (HOME_FACE_ORIGIN) auto_turn(wrap180(-head),now);
        break;
    case AS_HOME_FACE: home_done(now); break;
#endif
    default: auto_end(AS_FAIL,now); break;
    }
}
#endif
#if USE_AUTO_SEARCH
static const char *auto_name(uint8_t state)
{
    switch (state) {
    case AS_MOVE: return "MOVE";
    case AS_TURN90: case AS_START_TURN: return "TURN";
    case AS_ALIGN: return "ALIGN";
    case AS_APPROACH: return "NEAR";
    case AS_SPRAY: return "SPRAY";
    case AS_VERIFY: return "CHECK";
    case AS_HOME_DONE: return "HOME";
    case AS_DONE: return "DONE";
    case AS_NOTFOUND: return "EMPTY";
    case AS_FAIL: return "FAIL";
    case AS_ABORT: return "STOP";
    case AS_GOTO_CENTER: return "CENTER";
    default:
        if (state >= AS_HOME_ALIGN_BACK) return "FIX";
        if (state >= AS_CAL_BACK) return "CAL";
        if (state >= AS_HOME_TURN) return "HOME";
        return "SCAN";
    }
}
#if USE_LCD
static void auto_lcd(char *buf)
{
    uint8_t i;
    for (i=0;i<16;i++) buf[i]=' ';
    buf[16]=0;
    put_str(buf,AUTO_DRY_RUN ? "DRY " : "AUTO");
    put_str(buf+5,auto_name(event_id ? event_id : auto_state));
    buf[11]='L'; put_num(buf+12,leg<SPIRAL_LEGS?leg+1:leg,1);
    buf[13]='S'; put_num(buf+14,station,2);
    lcd_line(0,buf);
    for (i=0;i<16;i++) buf[i]=' ';
    if (no_wall && event_id) put_str(buf,"NO WALL");
    else {
        put_str(buf,"fs="); put_num(buf+3,(int16_t)best_str,4);
        put_str(buf+8,"fa="); put_num(buf+11,fire_ang,3);
    }
    lcd_line(1,buf);
}
#endif
static void event_color(uint16_t now)
{
    uint16_t t = (uint16_t)(now-event_at);
    if ((t/(event_id==AS_FAIL ? 125u:300u)) & 1u) pad_lightbar(0,0,0);
    else if (event_id==AS_NOTFOUND) pad_lightbar(255,255,255);
    else if (event_id==AS_FAIL) pad_lightbar(255,0,0);
    else pad_lightbar(0,255,0);
}
#endif
#if USE_SCAN
/* ESP32 每行最多 159 字元，S 的 fs 保留前方停車鎖；AF 的 fs 才是相對強度。 */
static void report_search(void)
{
    uart_puts("AF");
#if USE_AUTO_SEARCH
    uart_kv("as",event_id ? event_id : auto_state);
    uart_kv("lg",leg<SPIRAL_LEGS?leg+1:leg);
    uart_kv("st",station);
    uart_kv("sp",spray_cnt);
    uart_kv("px",pos_x); uart_kv("py",pos_y); uart_kv("hd",head);
    uart_kv("hm",(int16_t)home_cm);
    uart_kv("sv",(int16_t)speed_x10);
    uart_kv("tl",(int16_t)t90_left_ms);
    uart_kv("tr",(int16_t)t90_right_ms);
#else
    uart_puts(" as=0 lg=0 st=0 sp=0");
#endif
    uart_kv("bg",(int16_t)bg); uart_kv("fs",(int16_t)best_str);
    uart_kv("fa",fire_ang); uart_kv("dry",AUTO_DRY_RUN);
    uart_putc('\n');
}
#endif

/* ================= 主程式 ================= */
void main(void)
{
    static const uint8_t gear_max[3] = { 30, 35, 40 };
    static const uint8_t manual_max[3] = { 30, 55, 80 };
    static char line[17];
    int8_t   x = 0, y = 0, rx = 0;
    uint8_t  f1 = 0, f2 = 0, p1 = 0, p2 = 0, pr1, pr2, linked, unlocked, ctrl;
    int8_t   q_x = 0, q_y = 0, q_rx = 0;      // 上一包（用來比對）
    uint8_t  q_f1 = 0, q_f2 = 0;
    uint8_t  blink = 0, siren = 0, gear = 1, beeps = 0;
    uint8_t  fire = 0, fire_prev = 0, fire_cnt = 0, batt_low = 0, lamp = 0, pump = PUMP_OFF;
    uint8_t  mode = MODE_MAN, adc_phase = 0;
#if !USE_SCAN
    uint8_t scan_dir = 1, best_ang = 90;
    uint16_t a, best_val = 1023;
#else
    uint16_t t_report;
#endif
    uint8_t  rec = REC_IDLE, rec_n = 0;
#if !USE_AUTO_SEARCH
    uint8_t rec_i = 0, seg_t = 0;
    int8_t seg_l = 0, seg_r = 0;
    uint16_t t_rec = 0;
#endif
    int16_t  fwd, turn, l = 0, r = 0, ang = 90, target = 90;
#if !USE_RAMP
    int8_t l_sign = 0, r_sign = 0;
    uint16_t t_brake_l = 0, t_brake_r = 0;
#endif
    uint16_t now;
    uint16_t t_blink = 0, t_status = 0, t_lcd = 0;
    uint8_t bench_ready = 0; /* 試車版：解鎖後搖桿先回中 */
    uint8_t radar = 0, radar_tone = 0, reverse_blocked = 0;
    uint16_t t_sonar = 0, dist_cm = 0;
    uint8_t front_ir = 0, front_hold = 0;
    uint16_t t_adc = 0, t_batt = 0, t_beep = 0, t_servo = 0;
    uint16_t t_scan = 0, t_fire_seen = 0;
    uint16_t a_flame = 1023, batt_mv = 12000, a_ldr = 512;

#if USE_VOICE
    uint8_t last_voice = 0;
#endif
#if USE_VOICE_REC
    uint8_t last_rec = 0;
#endif
    init();
#if USE_MOTOR
    drive_off();
#endif
    servo_set_deg(90);
#if USE_LCD
    lcd_init();
    lcd_line(0, "LINK 30/55/80");
    lcd_line(1, "PS5 FIRE TRUCK");
#endif
    rec_n = ee_read(0);
    if (rec_n > REC_MAX_SEG) rec_n = 0;  // 新晶片 EEPROM 是 0xFF
    __delay_ms(300);
    uart_puts("PIC console ready\r\n");
#if USE_SCAN
    bg = flame_median5();
    t_report = millis();
    t_status = t_report - STATUS_MS/2;
#endif
#if USE_AUTO_SEARCH && USE_LEARN
    learn_load();
#endif
#if USE_AUTO_SEARCH && SELFTEST_TRIG
    uart_puts("TRIG"); uart_kv("a45",atan2_deg(1,1));
    uart_kv("a180",atan2_deg(0,-5)); uart_kv("r100",(int16_t)isqrt32(10000)); uart_putc('\n');
#endif

    while (1) {
        now = millis();

        /* 火焰每 25 ms 取樣。保留光敏及電池原有的 75 ms 週期，AN0 留空。 */
        if ((uint16_t)(now - t_adc) >= 25) {
            t_adc = now;
            a_flame = adc_read(1);
#if USE_BATT
            if (adc_phase == 1)
                batt_mv = (uint16_t)((uint32_t)adc_read(2) * 15000 / 1023); // ×5V×3
#endif
#if USE_LDR
            if (adc_phase == 2) {
                a_ldr = adc_read(4);
                lamp = update_lamp(a_ldr, lamp);
            }
#endif
            if (++adc_phase == 3) adc_phase = 0;

            /* 火焰判斷：連續 3 次超過門檻才算，避免閃一下就警報 */
#if USE_FLAME
  #if FLAME_LOW_IS_FIRE
            if (a_flame < FLAME_TH) { if (fire_cnt < 3) fire_cnt++; } else fire_cnt = 0;
  #else
            if (a_flame > FLAME_TH) { if (fire_cnt < 3) fire_cnt++; } else fire_cnt = 0;
  #endif
#endif
            fire = (fire_cnt >= 3);
#if !USE_SCAN
            if (fire) t_fire_seen = now;
#endif
        }
        batt_low = USE_BATT ? (batt_mv < BATT_LOW_MV) : 0;

#if USE_AUTO_SEARCH
        uint8_t fresh_sonar=0;
#endif
#if USE_SONAR
        if ((uint16_t)(now - t_sonar) >= 100) {
            t_sonar = now; dist_cm = sonar_cm();
#if USE_AUTO_SEARCH
            fresh_sonar=1;
#endif
        }
#endif
        /* ---------- 讀手把 ---------- */
        if (rx_new) {
            int8_t  nx, ny, nrx;
            uint8_t nf1, nf2;
            INTCONbits.GIEL = 0;
            nx = rx_x; ny = rx_y; nrx = rx_rx; nf1 = rx_f1; nf2 = rx_f2; rx_new = 0;
            INTCONbits.GIEL = 1;
            /* 按鍵與搖桿分別確認兩包，推動搖桿時仍能辨識三角鍵。 */
            if (!(nf1 & F_CONNECTED) || !(nf2 & F2_UNLOCK)) bench_ready = 0;
            else if (nx == 0 && ny == 0 && q_x == 0 && q_y == 0) bench_ready = 1;
            if (nx == q_x && ny == q_y) { x = nx; y = ny; }
            if (nx == 0 && ny == 0) { x = 0; y = 0; }
            if (nrx == q_rx) rx = nrx;
            if (nf1 == q_f1 && nf2 == q_f2) { f1 = nf1; f2 = nf2; }
            q_x = nx; q_y = ny; q_rx = nrx; q_f1 = nf1; q_f2 = nf2;
        }
        /* 收到有效封包就重新倒數，量超音波期間到達的封包也算新資料。 */
        INTCONbits.GIEL = 0; linked = (rx_watchdog_ms != 0); INTCONbits.GIEL = 1;
        if (!linked) { bench_ready = 0; f1 = f2 = q_f1 = q_f2 = 0; }
        linked = linked && (f1 & F_CONNECTED);
        unlocked = linked && (f2 & F2_UNLOCK);
        ctrl     = unlocked;                     // 只有解鎖後才能操作
#if !USE_AUTO_SEARCH
        pump = pump_mode(now, fire, ctrl, pump_key);
        pump_output(pump);
#endif

        if (!ctrl) {
            x = y = rx = 0;
            p1 = f1; p2 = f2;                    // 解鎖那一刻不要被當成按鍵
            siren = 0; beeps = 0;
            if (rec == REC_ON) { ee_write(0, rec_n); }
            rec = REC_IDLE;
            if (mode != MODE_MAN) mode = MODE_MAN;
            target = 90;
            if (!linked) lb_r = lb_g = lb_b = 1; // 重連時重送燈條
        }

        /* ---------- 按鍵（剛按下） ---------- */
        pr1 = (uint8_t)(f1 & ~p1);  p1 = f1;
        pr2 = (uint8_t)(f2 & ~p2 & ~(F2_UP | F2_DOWN)); /* 試車不錄製、不回放 */  p2 = f2;
        if (!ctrl) { pr1 = 0; pr2 = 0; }

        if (pr1 & F_TRIANGLE) siren ^= 1;
        HEADLIGHT = lamp;
#if USE_AUTO_SEARCH
        if (auto_state) pr1 &= (uint8_t)~(F_R1 | F_L1);  /* 自動過程保留手動檔位 */
#endif
        if ((pr1 & F_R1) && gear < 2) { gear++; beeps = (uint8_t)((gear + 1) * 2); t_beep = now; }
        if ((pr1 & F_L1) && gear > 0) { gear--; beeps = (uint8_t)((gear + 1) * 2); t_beep = now; }

#if USE_AUTO_SEARCH
        now = millis();
        uint8_t sq, recent;
        INTCONbits.GIEL = 0;
        sq = square_event;
        square_event = 0;
        recent = auto_link;
        INTCONbits.GIEL = 1;
        if (event_id && (uint16_t)(now-event_at) >= EVENT_LB_MS) event_id = 0;
        if (wait_neutral && ctrl && !q_x && !q_y && iabs(q_rx)<=10 &&
            !(f2 & F2_SQUARE) && pump_key==KEY_READY) wait_neutral = 0;
        if (wait_clear && fire_cnt==0 && !event_id) wait_clear = 0;
        if (!auto_state && sq==2 && recent && ctrl && bench_ready && !wait_neutral &&
            !batt_low && !q_x && !q_y && iabs(q_rx)<=10 && pump_key==KEY_READY) {
            auto_begin(now);
            mode = MODE_MAN;
        }
        if (auto_state) {
            if (!ctrl || !recent || batt_low || (pr2 & F2_R3)) auto_cancel=1;
            auto_tick(now,ang,dist_cm,fresh_sonar,front_ir
#if USE_FRONT_IR
                      || FRONT_IR_ACTIVE
#endif
                     );
            target = auto_target;
            mode = MODE_MAN;
            if (!auto_state) { bench_ready=0; x=y=rx=0; }
        } else if (ctrl && sq==1 && !wait_neutral) {
            event_id=0;
            if (mode==MODE_MAN) { mode=MODE_PATROL; scan_start(0,&target); }
            else { mode=MODE_MAN; target=90; }
        }
        if (auto_state || wait_neutral || wait_clear) {
            fire_hold = 0;
            pump = PUMP_OFF;
            if (auto_state) {
                if (!AUTO_DRY_RUN && auto_water && !auto_cancel) pump=PUMP_AUTO;
            } else if (!wait_neutral && ctrl && pump_key==KEY_HELD) pump=PUMP_MANUAL;
        } else pump = pump_mode(now,fire,ctrl,pump_key);
        if (auto_state) {
            INTCONbits.GIEL = 0;
            SPRAY = !auto_cancel && !pulse_done && pump==PUMP_AUTO;
            INTCONbits.GIEL = 1;
        } else pump_output(pump);
#else
        if (pr2 & F2_SQUARE) {
#if USE_SCAN
            if (mode==MODE_MAN) { mode=MODE_PATROL; scan_start(0,&target); }
#else
            if (mode==MODE_MAN) { mode=MODE_PATROL; target=ANG_MIN; scan_dir=1; best_val=1023; t_scan=now; }
#endif
            else { mode=MODE_MAN; target=90; }
        }
#endif
        if (pr2 & F2_R3) { mode = MODE_MAN; target = 90; }

#if !USE_AUTO_SEARCH
        /* ↑ 和 ↓ 已在中斷裡分別處理噴水及錄音。只在舊版保留暫停中的錄製與回放。 */
        /* ---------- 行車紀錄：↑ 錄製、↓ 回放 ---------- */
        if (pr2 & F2_UP) {
            if (rec == REC_ON) { rec = REC_IDLE; ee_write(0, rec_n); pad_rumble(150); }
            else { rec = REC_ON; rec_n = 0; seg_l = (int8_t)l; seg_r = (int8_t)r; seg_t = 0; t_rec = now; pad_rumble(150); }
        }
        if ((pr2 & F2_DOWN) && rec != REC_ON) {
            if (rec == REC_PLAY) rec = REC_IDLE;
            else if (rec_n > 0) {
                rec = REC_PLAY; rec_i = 0;
                seg_l = (int8_t)ee_read(1); seg_r = (int8_t)ee_read(2); seg_t = ee_read(3);
                t_rec = now;
            }
        }

#endif
        /* ---------- 左搖桿 → 左右輸出 ---------- */
        fwd  = Y_INVERT ? -y : y;
        turn = TURN_INVERT ? -x : x;
#if G2_STRAIGHT
        if (gear==1 && !auto_state && !wait_neutral && !fire && !pump && ctrl && bench_ready)
            turn = g2_steer(fwd,turn);
#endif
        if (fire && fwd > 0) fwd = 0;            // 有火：不能往前
        if (!bench_ready || !ctrl) { fwd = 0; turn = 0; }
        /* 手把的正負極限可能送出 99。只在直推到底時補成滿行程。 */
        if (mode == MODE_MAN && !turn && iabs(fwd)==99)
            fwd = fwd<0 ? -100 : 100;
        l = clamp100(fwd + turn);
        r = clamp100(fwd - turn);

#if !USE_AUTO_SEARCH
        if (rec == REC_PLAY) {
            if (iabs(x) > 20 || iabs(y) > 20) rec = REC_IDLE;    // 搖桿一動就中止
            else {
                if ((uint16_t)(now - t_rec) >= (uint16_t)seg_t * REC_TICK_MS) {
                    rec_i++;
                    if (rec_i >= rec_n) { rec = REC_IDLE; pad_rumble(150); }
                    else {
                        seg_l = (int8_t)ee_read((uint8_t)(1 + rec_i * 3));
                        seg_r = (int8_t)ee_read((uint8_t)(2 + rec_i * 3));
                        seg_t = ee_read((uint8_t)(3 + rec_i * 3));
                        t_rec = now;
                    }
                }
                l = seg_l; r = seg_r;
            }
        } else if (rec == REC_ON && (uint16_t)(now - t_rec) >= REC_TICK_MS) {
            t_rec = now;
            seg_t++;
            if (iabs(l - seg_l) > 10 || iabs(r - seg_r) > 10 || seg_t == 255) {
                if (rec_n < REC_MAX_SEG) {
                    ee_write((uint8_t)(1 + rec_n * 3), (uint8_t)seg_l);
                    ee_write((uint8_t)(2 + rec_n * 3), (uint8_t)seg_r);
                    ee_write((uint8_t)(3 + rec_n * 3), seg_t);
                    rec_n++;
                } else {                         // 滿了自動停止
                    rec = REC_IDLE; ee_write(0, rec_n); pad_rumble(400);
                }
                seg_l = (int8_t)l; seg_r = (int8_t)r; seg_t = 0;
            }
        }

#endif
#if USE_AUTO_SEARCH
        if (auto_state || wait_neutral) {
            l = r = 0;
            if (!AUTO_DRY_RUN && auto_state && !auto_cancel && !auto_water) {
                l = auto_l; r = auto_r;
            }
        }
#endif
#if USE_FRONT_IR
        front_ir = front_guard(FRONT_IR_ACTIVE, millis(), x == 0 && y == 0, &l, &r, &front_hold);
#if USE_AUTO_SEARCH
        if (auto_state && front_hold && auto_l+auto_r>0) {
            /* 保護觸發時停下，不可把受阻的時間當作已走的距離。 */
            cut_auto();
        }
#endif
#endif
#if USE_SONAR && !SONAR_FRONT
        /* 依實際後退指令判斷，含錄製回放。原地旋轉可用。 */
        if (ctrl && l + r < 0) {
            radar = reverse_level(dist_cm);
            if (dist_cm == 0 || radar == 4) reverse_blocked = 1;
            else if (dist_cm >= 8 && dist_cm != 999) reverse_blocked = 0;
            if (reverse_blocked) {
                l = r = 0;
                if (radar) radar = 4;
            }
        } else {
            radar = 0;
            reverse_blocked = 0;
        }
        radar_tone = radar_pulse(radar, now);
#endif
#if USE_RAMP
        l = ramp_step(0,l,now);
        r = ramp_step(1,r,now);
#else
        if (l_sign != 0 && sign(l) != 0 && sign(l) != l_sign) t_brake_l = now;
        if (r_sign != 0 && sign(r) != 0 && sign(r) != r_sign) t_brake_r = now;
        l_sign = sign(l); r_sign = sign(r);
        if ((uint16_t)(now - t_brake_l)<SWITCH_BRAKE_MS) l=0;
        if ((uint16_t)(now - t_brake_r)<SWITCH_BRAKE_MS) r=0;
#endif
        uint8_t drive_gear = gear;
        uint8_t enable_drive = (ctrl && bench_ready);
#if USE_AUTO_SEARCH
        if (auto_state) {
            drive_gear = AUTO_GEAR;
            enable_drive = ctrl && !auto_cancel && !AUTO_DRY_RUN && !auto_water;
        }
        if (wait_neutral) enable_drive = 0;
#endif
#if USE_MOTOR
        INTCONbits.GIEL=0;
#if USE_AUTO_SEARCH
        if (auto_state && (auto_cancel || pulse_done)) enable_drive=0;
#endif
        DRV_SLP = enable_drive && rx_watchdog_ms;
        INTCONbits.GIEL=1;
#endif
        /* 手動試車專用，自動行程沿用校正前的檔位。 */
        uint8_t drive_max = gear_max[drive_gear];
        if (mode == MODE_MAN && ((l>0 && r>0) || (l<0 && r<0))
#if USE_AUTO_SEARCH
            && !auto_state && !wait_neutral
#else
            && rec != REC_PLAY
#endif
        ) {
            drive_max = manual_max[drive_gear];
            /* 僅手動直行大推時提早給力，兩側都必須已通過停車與換向保護。
             * 推到底時從 60 起步，原斜坡追上後接手。各檔輸出上限不變。 */
            if (!turn && !fire && !pump && l == r && iabs(fwd) > 58) {
                int16_t start = iabs(fwd) - 40;
                if (iabs(l) < start) l = r = l > 0 ? start : -start;
            }
        }
        motor_set(0,enable_drive ? l : 0,drive_max);
        motor_set(1,enable_drive ? r : 0,drive_max);
#if USE_AUTO_SEARCH
        /* 中斷可能在計算占空比期間接手，寫入後再次落實停車。 */
        if (auto_state && (auto_cancel || pulse_done)) stop_outputs();
#endif

        /* ---------- 雲台 ---------- */
        if (ctrl && iabs(rx) > 10
#if USE_AUTO_SEARCH
            && !auto_state && !wait_neutral
#endif
        ) {             // 右搖桿：手動，蓋過巡邏
            mode = MODE_MAN;
            target = 90 - (int16_t)rx * 60 / 100;   // 往右推 → 往右轉（方向反了就把 - 改 +）
        }
#if USE_SCAN
        if (mode==MODE_PATROL && scan_tick(now,ang,&target)) {
            if (best_str >= TH_SUSPECT) {
                mode=MODE_AIM; target=fire_ang;
                t_fire_seen=t_scan=now;
                pad_rumble(500);
            } else scan_start(0,&target);
        }
        if (mode==MODE_AIM && ang==target && (uint16_t)(now-t_scan)>=SCAN_SETTLE_MS) {
            t_scan=now;
            best_str=flame_strength(flame_median5());
            if (best_str >= TH_SUSPECT - TH_HYST) t_fire_seen=now;
            else if ((uint16_t)(now-t_fire_seen)>=AIM_LOST_MS) {
                mode=MODE_PATROL; scan_start(0,&target);
            }
        }
#else
        if (mode == MODE_PATROL && (uint16_t)(now - t_scan) >= SCAN_STEP_MS) {
            t_scan = now;
            a = a_flame;
#if FLAME_LOW_IS_FIRE
            if (a < best_val) { best_val = a; best_ang = (uint8_t)ang; }
#else
            if ((uint16_t)(1023 - a) < best_val) { best_val = (uint16_t)(1023 - a); best_ang = (uint8_t)ang; }
#endif
            if (scan_dir) target = ang + SCAN_STEP; else target = ang - SCAN_STEP;
            if (target >= ANG_MAX || target <= ANG_MIN) {      // 掃完一趟
                if (best_val < FLAME_TH) { mode = MODE_AIM; target = best_ang; t_fire_seen = now; pad_rumble(500); }
                scan_dir ^= 1; best_val = 1023;
            }
        }
        if (mode == MODE_AIM && !fire && (uint16_t)(now - t_fire_seen) >= AIM_LOST_MS) {
            mode = MODE_PATROL; best_val = 1023; t_scan = now;
        }
#endif
        if ((uint16_t)(now - t_servo) >= 20) {   // 每 20 ms 最多轉 ANG_SLEW 度
            t_servo = now;
            if (target < ANG_MIN) target = ANG_MIN;
            if (target > ANG_MAX) target = ANG_MAX;
#if !USE_SCAN
            if (mode == MODE_PATROL) ang = target;
            else
#endif
            if (ang < target) ang = (ang + ANG_SLEW < target) ? ang + ANG_SLEW : target;
            else if (ang > target) ang = (ang - ANG_SLEW > target) ? ang - ANG_SLEW : target;
            servo_set_deg(ang);
        }

        /* 發現火源的那一刻：震一下 */
        if (fire && !fire_prev && linked) pad_rumble(600);
        fire_prev = fire;

        /* ---------- 警笛、嗶聲、警示燈 ---------- */
        if (siren || fire) {
#if BUZZER_ACTIVE
            tone_set(((now / 250) & 1) ? 500 : 0);              // 有源：嗶—嗶—嗶 斷續響
#else
            tone_set(((now / 400) & 1) ? 526 : 769);           // 950 Hz / 650 Hz
#endif
            if ((uint16_t)(now - t_blink) >= 150) { t_blink = now; blink ^= 1; }
            LED1 = LED2 = blink;
            LED3 = LED4 = !blink;
        } else if (!linked) {
            tone_set(0);
            if ((uint16_t)(now - t_blink) >= 500) { t_blink = now; blink ^= 1; }
            LED1 = LED2 = LED3 = LED4 = blink;   // 沒連線：4 顆慢閃
        } else {
            if (radar) {
                beeps = 0;
                tone_set(radar_tone ? 417 : 0);
            } else if (beeps) {
                if ((uint16_t)(now - t_beep) >= 80) { t_beep = now; beeps--; }
                tone_set((beeps & 1) ? 417 : 0);              // 1.2 kHz
            } else {
                tone_set(0);
            }
            LED1 = LED2 = LED3 = LED4 = 0;
        }

#if DRIVE_DIAG
        {
            char sound=0, direction=0;
            uint8_t nfc;
            INTCONbits.GIEL=0;
            nfc=(nfc_beep_ms!=0);
            INTCONbits.GIEL=1;
            if (nfc) sound='N';
            else if (tone_half_us) sound=fire?'F':siren?'S':radar?'R':'G';
            if (ctrl && !auto_state && !wait_neutral && (x || y))
                direction=turn?'T':((Y_INVERT ? -y : y)>0?'F':'R');
            trace_drive(now,direction,sound,front_ir);
        }
#endif
        /* ---------- 手把燈條與震動 ---------- */
        if (linked) {
            if (!unlocked)               pad_lightbar(160, 0, 255);   // 紫：等刷卡
#if USE_AUTO_SEARCH
            else if (event_id && event_id!=AS_ABORT) event_color(now);
#endif
            else if (fire)               pad_lightbar(255, 0, 0);
            else if (batt_low) {
                pad_lightbar(255, 200, 0);
                if ((uint16_t)(now - t_batt) >= BATT_RUMBLE_MS) { t_batt = now; pad_rumble(300); }
            }
            else if (siren)              { if ((now / 400) & 1) pad_lightbar(255, 0, 0); else pad_lightbar(0, 0, 255); }
            else if (rec == REC_ON)      pad_lightbar(255, 255, 255); // 錄製：白
            else if (rec == REC_PLAY)    pad_lightbar(0, 255, 0);     // 回放：綠
#if USE_HEAT
            else if (mode != MODE_MAN
#if USE_AUTO_SEARCH
                     || auto_state
#endif
                    ) heat_show(now);
#else
            else if (mode != MODE_MAN) pad_lightbar(200,0,200);
#endif
            else pad_lightbar(0, 0, 255);
#if USE_HEAT
            if (!unlocked || fire || batt_low || siren || rec != REC_IDLE ||
#if USE_AUTO_SEARCH
                event_id || (!auto_state && mode == MODE_MAN)
#else
                mode == MODE_MAN
#endif
               ) heat_reset();
#endif
        }

        /* ---------- LCD ---------- */
#if USE_LCD
        if ((uint16_t)(now - t_lcd) >= LCD_MS) {
#if USE_VOICE_REC
            if (VOICE_REC) {
                t_lcd = now;
                lcd_line(0,"RECORDING");
                lcd_line(1,"RELEASE TO STOP");
            } else
#endif
#if USE_AUTO_SEARCH
            if (auto_state || (event_id && linked && unlocked && !pump)) {
                t_lcd = now;
                auto_lcd(line);
            } else
#endif
            {
            char *p = line;
            uint8_t i;
            t_lcd = now;
            for (i = 0; i < 16; i++) line[i] = ' ';
            line[16] = 0;
            if (pump == PUMP_AUTO)    put_str(p, fire ? "FIRE! PUMP ON" : "PUMP ON");
            else if (pump == PUMP_MANUAL) put_str(p, "MANUAL PUMP ON");
            else if (!linked)         put_str(p, "NO PAD");
            else if (!unlocked)       put_str(p, "LOCKED TAP CARD");
            else if (front_hold)      put_str(p, front_ir ? "FRONT STOP" : "CENTER STICK");
            else if (reverse_blocked) put_str(p, "REAR STOP");
            else {
                *p++ = 'G'; *p++ = (char)('1' + gear); p++;
                p = put_str(p, mode == MODE_PATROL ? "PAT" : mode == MODE_AIM ? "AIM" : "MAN");
                if (siren) put_str(p, " SIREN");
                else if (dist_cm > 0 && dist_cm < 999) {
                    put_str(p, " R:"); put_num(p + 3, (int16_t)dist_cm, 3); put_str(p + 6, "cm");
                }
            }
            lcd_line(0, line);

            /* 兩個感測值在未連手把時也能查看。不顯示未接線的電池電壓。 */
            for (i = 0; i < 16; i++) line[i] = ' ';
#if USE_LDR
            line[0] = 'L'; put_num(line + 1, (int16_t)a_ldr, 4);
#endif
#if USE_FRONT_IR
            put_str(line + 6, front_ir ? "IR:1" : "IR:0");
#endif
            put_str(line + 11, lamp ? "ON" : "OFF");
#if DRIVE_DIAG
            if (trace_move && ctrl && !auto_state) trace_line(line);
#endif
#if USE_LCD
            link_line(line, millis());
#endif
            lcd_line(1, line);
            }
        }
#endif

#if USE_VOICE
        /* 另起一行，避免原有狀態行超過 ESP32 的 160 位元組緩衝區。 */
#if USE_VOICE_REC
        if (VOICE_REC != last_rec) {
            last_rec = VOICE_REC;
            uart_puts(last_rec ? "VOICE REC ON\n" : "VOICE REC OFF\n");
        }
#endif
        if (voice_count != last_voice) {
            last_voice = voice_count;
            uart_puts("VOICE PLAYE\n");
        }
#endif
#if USE_SCAN
        if ((uint16_t)(now-t_report) >= STATUS_MS) {
            t_report=now;
            report_search();
        }
#endif
        /* ---------- 狀態行（給手機儀表板） ---------- */
        if ((uint16_t)(now - t_status) >= STATUS_MS) {
            t_status = now;
            uart_puts("S");
            uart_kv("ul", unlocked);
            uart_kv("pad", linked);
            uart_kv("bz", buz_starts);
            uart_kv("md", mode);
            uart_kv("sr", siren);
            uart_kv("g", drive_gear + 1);
            uart_kv("l", l);
            uart_kv("r", r);
            uart_kv("fl", (int16_t)a_flame);
            uart_kv("fi", fire);
            uart_kv("pm", pump);
            uart_kv("ag", ang);
            /* 未啟用電池監測，試車時縮短輸出 */
#if USE_LDR
            uart_kv("ldr", (int16_t)a_ldr);
#endif
#if USE_FRONT_IR
            uart_kv("ir", front_ir);
            uart_kv("fs", front_hold);
#endif
            uart_kv("hl", lamp);
            uart_kv("rc", rec);
            uart_kv("rn", rec_n);
            uart_kv("bad", (int16_t)(rx_bad & 0x7FFF));
            uart_kv("d", (int16_t)dist_cm);
            uart_kv("rad", radar);
            uart_kv("arm", bench_ready);
            uart_kv("stop", reverse_blocked);
            uart_puts("\n");
        }
    }
}
