/*
 * ps5_lab — PS5 履帶消防車「控制台展示版」(PIC18F4520, XC8)
 *
 *   還沒有車體／馬達驅動／測距時先用的版本：手把、警笛、雲台、找火、大燈、
 *   電池監測、LCD、EEPROM 行車紀錄、NFC 解鎖、手機儀表板都能先測。
 *   馬達程式保留在裡面，零件到了把 USE_MOTOR 改成 1 就會動。
 *
 *   接線（和完整版相同的腳位；標「暫時」的是沒有 S8050 時的接法）：
 *     UART     : RC7 (26) ← ESP32 GPIO17 直接接
 *                RC6 (25) → 1kΩ → ESP32 GPIO16，GPIO16 再接 2kΩ 到 GND
 *     SG90     : RC3 (18) 訊號（橘線），紅線 5V、棕線 GND
 *     警示燈   : RD7 RD6 (30 29) 紅色、RD5 RD4 (28 27) 藍色，各串 470Ω 到 GND
 *     大燈     : RD3 (22) → 330Ω → 白光 LED → GND，兩顆各用一顆 330Ω（暫時：直接推）
 *     蜂鳴器   : RB0 (33) → 220Ω → 無源蜂鳴器 → GND（暫時：直接推，比較小聲）
 *     噴水指示 : RB1 (34) → 330Ω → LED → GND（暫時：用 LED 代替水泵）
 *     火焰感測 : RA1/AN1 (3) ← 模組 AO，模組 VCC 5V（先用膠帶黏在伺服臂上）
 *     電池電壓 : RA2/AN2 (4) ← 電池＋ → 20kΩ → RA2 → 10kΩ → GND（8 節 12V 一定要用 1/3 分壓）
 *     光敏電阻 : RA5/AN4 (7) ← 5V → GL5528 → RA5 → 10kΩ → GND
 *     LCD1602  : I2C 背板 4 腳：GND、VCC 接 5V、SDA → RB2 (35)、SCL → RB3 (36)
 *                對比用背板後面的藍色可變電阻調（一字起子轉）
 *     GND      : PIC、ESP32、兩片 LM2596、電池全部共地
 *
 *   手把（要先刷 NFC 卡解鎖；ESP32 的 NFC 沒開時一連線就是解鎖）：
 *     △        警笛＋紅藍燈 開／關
 *     L1 / R1  降檔／升檔，嗶聲次數 = 檔位
 *     右搖桿左右  轉雲台；R3（按右搖桿）雲台回正（USE_LDR = 0 時 R3 也切換大燈）
 *     □        巡邏：雲台來回掃描找火，找到就停在火的方向並警報
 *     ↑        行車紀錄：開始／停止錄製（錄左搖桿）
 *     ↓        回放錄好的紀錄（左搖桿一動就中止）
 *     ○ × ← →  切換 4 顆警示燈（警笛關閉時）
 *
 *   ESP32 → PIC 每 20 ms 一包 7 bytes：
 *     0xAA, x, y, rx, f1, f2, chk = x ^ y ^ rx ^ f1 ^ f2
 *     f1 : bit0 已連線, bit1 ○, bit2 ←, bit3 →, bit4 ×, bit5 △, bit6 L1, bit7 R1
 *     f2 : bit0 □, bit1 ↑, bit2 ↓, bit3 R3, bit4 已解鎖
 *   PIC → ESP32：
 *     "!R 300\n"   手把震動 300 ms
 *     "!L r g b\n" 燈條顏色
 *     "S k=v ...\n" 每 0.5 秒的狀態（手機儀表板用）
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
#define USE_MOTOR        1         // 車體＋DRV8833 裝好後改成 1
#define USE_FLAME        1         // 火焰感測已接 = 1（沒接時腳位浮接會誤判）
#define USE_BATT         0         // 電池分壓已接 = 1（還沒接先 0，不然會亂報低電量）
#define USE_LDR          0         // 光敏電阻已接 = 1；0 = 大燈改用 R3 手動開關
#define USE_LCD          1         // LCD1602 已接 = 1
#define BUZZER_ACTIVE    1         // 有源蜂鳴器（直接接電就會叫）= 1；無源蜂鳴器 = 0
#define USE_SONAR        1         // HC-SR04/05 超音波：Trig = 第 23 腳 RC4、Echo = 第 24 腳 RC5
#define BUZZER_LOWSIDE   1         // 1 = 蜂鳴器「+」接 5V、「−」接 33 腳和 37 腳（PIC 拉低＝響，比較大聲）

/* ================= 可調參數 ================= */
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
#define REC_MAX_SEG      85        // (256-1)/3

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

/* ================= 腳位 ================= */
#define LED1        LATDbits.LATD7
#define LED2        LATDbits.LATD6
#define LED3        LATDbits.LATD5
#define LED4        LATDbits.LATD4
#define HEADLIGHT   LATDbits.LATD3
#define L_DIR       LATDbits.LATD0
#define R_DIR       LATDbits.LATD2
#define DRV_SLP     LATDbits.LATD1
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

#define PWM_FULL    1023

/* 雲台模式 */
#define MODE_MAN    0
#define MODE_PATROL 1
#define MODE_AIM    2

/* 行車紀錄狀態 */
#define REC_IDLE    0
#define REC_ON      1
#define REC_PLAY    2

/* ================= ISR 與 main 共用 ================= */
static volatile uint16_t ms_ticks;
static volatile int8_t   rx_x, rx_y, rx_rx;
static volatile uint8_t  rx_f1, rx_f2, rx_new;
static volatile uint16_t rx_watchdog_ms, rx_bad, rx_good;
static volatile uint16_t servo_us = SERVO_CENTER_US;
static volatile uint16_t tone_half_us;
static volatile uint8_t buz_starts; /* 計算蜂鳴器由靜音變為鳴叫的次數 */
static uint16_t nfc_beep_ms;      /* 僅中斷使用，每毫秒倒數。 */
static volatile uint8_t nfc_beep_count;

/* ================= 中斷 ================= */
void __interrupt() isr(void)
{
    if (INTCONbits.TMR0IF) {                     /* Timer0：1 ms */
        TMR0L += 6;
        INTCONbits.TMR0IF = 0;
        ms_ticks++;
        if (rx_watchdog_ms) rx_watchdog_ms--;
        if (nfc_beep_ms) nfc_beep_ms--;
    }

    if (PIR1bits.TMR1IF) {                       /* Timer1：SG90 脈衝 */
        static uint8_t high = 0;
        uint16_t t;
        PIR1bits.TMR1IF = 0;
        if (high) { SERVO_PIN = 0; high = 0; t = SERVO_FRAME_US - servo_us; }
        else      { SERVO_PIN = 1; high = 1; t = servo_us; }
        t = (uint16_t)(0u - t);
        TMR1H = (uint8_t)(t >> 8);
        TMR1L = (uint8_t)t;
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
                    rx_f1 = buf[3];
                    /* 連續兩個有效封包確認刷卡邊緣，與搖桿、手把連線獨立。 */
                    static uint8_t prev_tap, stable_tap;
                    uint8_t tap = buf[4] & F2_NFC_TAP;
                    if (tap == prev_tap && tap != stable_tap) {
                        stable_tap = tap;
                        if (tap) { nfc_beep_ms = NFC_BEEP_MS; nfc_beep_count++; }
                    }
                    prev_tap = tap;
                    rx_f2 = buf[4] & (uint8_t)~F2_NFC_TAP;
                    rx_watchdog_ms = LINK_TIMEOUT_MS;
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
    LATB = 0x11;  TRISB = 0b11001100;   // RB0+RB4 蜂鳴器（高＝不響）、RB1 噴水、RB2 SDA、RB3 SCL
#else
    LATB = 0x00;  TRISB = 0b11001100;   // RB0 蜂鳴器、RB1 噴水、RB2 SDA、RB3 SCL（放開＝高）
#endif
    INTCON2bits.RBPU = 0;               // PORTB 內部上拉（I2C 備用上拉）
    LATD = 0x00;  TRISD = 0x00;         // SLP = 0：驅動板休眠
    LATE = 0x00;  TRISE = 0x07;         // RE0~RE2 沒用到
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

    RCONbits.IPEN = 0;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;
}

/* ================= 小工具 ================= */
static uint16_t millis(void)
{
    uint16_t t;
    INTCONbits.GIE = 0;  t = ms_ticks;  INTCONbits.GIE = 1;
    return t;
}

#if USE_SONAR
/* 微秒計時：Timer0 每格 4 us（每 1 ms 中斷一次），16 位元會繞回，只拿來量 < 60 ms 的時間差 */
static uint16_t us_now(void)
{
    uint16_t m, frac;
    uint8_t l;
    INTCONbits.GIE = 0;
    m = ms_ticks;
    l = TMR0L;
    if (INTCONbits.TMR0IF) { m++; frac = (uint16_t)l * 4u; }
    else                   { frac = (uint16_t)(uint8_t)(l - 6u) * 4u; }
    INTCONbits.GIE = 1;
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
    while (!TXSTAbits.TRMT);
    TXREG = c;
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
    ADCON0 = (uint8_t)((ch << 2) | 0x01);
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
    INTCONbits.GIE = 0;  tone_half_us = half_us;  INTCONbits.GIE = 1;
}

static void servo_set_deg(int16_t deg)
{
    uint16_t us;
    if (deg < ANG_MIN) deg = ANG_MIN;
    if (deg > ANG_MAX) deg = ANG_MAX;
    us = (uint16_t)((int16_t)SERVO_CENTER_US + (deg - 90) * SERVO_US_PER_DEG);
    INTCONbits.GIE = 0;  servo_us = us;  INTCONbits.GIE = 1;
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
    INTCONbits.GIE = 0;
    EECON2 = 0x55;
    EECON2 = 0xAA;
    EECON1bits.WR = 1;
    INTCONbits.GIE = 1;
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
static void lcd_send(uint8_t c, uint8_t rs)
{
    uint8_t hi = (uint8_t)((c & 0xF0) | LCD_BL | rs);
    uint8_t lo = (uint8_t)(((c << 4) & 0xF0) | LCD_BL | rs);
    if (!lcd_addr) return;
    i2c_start();
    i2c_write((uint8_t)(lcd_addr << 1));
    i2c_write(hi | LCD_EN); i2c_write(hi);
    i2c_write(lo | LCD_EN); i2c_write(lo);
    i2c_stop();
    __delay_us(50);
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

static void lcd_data(uint8_t c) { lcd_send(c, LCD_RSB); }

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
    lcd_cmd(row ? 0xC0 : 0x80);
    for (i = 0; i < 16; i++) lcd_data((uint8_t)(*s ? *s++ : ' '));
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

/* ================= 馬達（USE_MOTOR = 1 才會輸出） ================= */
static void side_out(uint8_t right, uint8_t dir, uint16_t duty, uint8_t brake)
{
#if USE_MOTOR
    if (!right) {
        if (brake) { CCP1CON = 0x00; LATCbits.LATC2 = 1; L_DIR = 1; }
        else { L_DIR = dir; CCPR1L = (uint8_t)(duty >> 2); CCP1CON = (uint8_t)(0x0C | ((duty & 3) << 4)); }
    } else {
        if (brake) { CCP2CON = 0x00; LATCbits.LATC1 = 1; R_DIR = 1; }
        else { R_DIR = dir; CCPR2L = (uint8_t)(duty >> 2); CCP2CON = (uint8_t)(0x0C | ((duty & 3) << 4)); }
    }
#else
    (void)right; (void)dir; (void)duty; (void)brake;
#endif
}

/* 架空試車：一檔正轉的起步補償。馬達各自計時，停止、反轉立即取消。 */
#define FIRST_START_MS 150u
static void motor_set(uint8_t right, int16_t v, uint8_t max_pct, uint16_t now)
{
    static uint16_t start_time[2];
    static uint8_t started[2], assist[2];
    uint16_t pct, d;
    if (v <= 0) { started[right] = 0; assist[right] = 0; }
    if (v == 0) { side_out(right, 0, 0, 0); return; }
    pct = (uint16_t)iabs(v);
    if (pct > 100) pct = 100;
    if (v > 0) {
        if (!started[right]) {
            started[right] = 1;
            start_time[right] = now;
            assist[right] = (max_pct == 30);
        }
        if (max_pct != 30 || (uint16_t)(now - start_time[right]) >= FIRST_START_MS)
            assist[right] = 0;
        if (max_pct == 30) {
            /* 正常 30~45% 。起步依搖桿比例補償，達半行程時最多 50%。 */
            if (assist[right]) pct = 40u + (pct < 50u ? pct / 5u : 10u);
            else pct = 30u + pct * 15u / 100u;
        } else {
            const uint16_t cap = (max_pct == 35) ? 50u : 60u;
            pct = 30u + pct * (cap - 30u) / 100u;
        }
    } else {
        pct = MIN_PCT + pct * (uint16_t)(max_pct - MIN_PCT) / 100;
    }
    d = (uint16_t)((uint32_t)pct * PWM_FULL / 100);
    if (v > 0) side_out(right, 0, d, 0);
    else       side_out(right, 1, PWM_FULL - d, 0);
}

/* ================= 主程式 ================= */
void main(void)
{
    static const uint8_t gear_max[3] = { 30, 35, 40 };
    static char line[17];
    int8_t   x = 0, y = 0, rx = 0;
    uint8_t  f1 = 0, f2 = 0, p1 = 0, p2 = 0, pr1, pr2, linked, unlocked, ctrl;
    int8_t   q_x = 0, q_y = 0, q_rx = 0;      // 上一包（用來比對）
    uint8_t  q_f1 = 0, q_f2 = 0;
    uint8_t  leds = 0, blink = 0, siren = 0, gear = 1, beeps = 0;
    uint8_t  fire = 0, fire_prev = 0, fire_cnt = 0, batt_low = 0, lamp = 0, spray_on = 0;
    uint8_t  mode = MODE_MAN, scan_dir = 1, best_ang = 90, adc_ch = 0;
    uint8_t  rec = REC_IDLE, rec_n = 0, rec_i = 0, seg_t = 0;
    int8_t   seg_l = 0, seg_r = 0;
    int16_t  fwd, turn, l = 0, r = 0, ang = 90, target = 90;
    int8_t   l_sign = 0, r_sign = 0;
    uint16_t now, a, best_val = 1023;
    uint16_t t_blink = 0, t_status = 0, t_lcd = 0, t_brake_l = 0, t_brake_r = 0;
    uint8_t bench_ready = 0; /* 試車版：解鎖後搖桿先回中 */
    uint8_t radar = 0, radar_tone = 0, reverse_blocked = 0;
    uint16_t t_sonar = 0, dist_cm = 0;
    uint16_t t_adc = 0, t_batt = 0, t_spray = 0, t_beep = 0, t_servo = 0;
    uint16_t t_scan = 0, t_fire_seen = 0, t_rec = 0;
    uint16_t a_flame = 1023, batt_mv = 12000, a_ldr = 512, temp_c = 0;

    init();
    side_out(0, 0, 0, 0);
    side_out(1, 0, 0, 0);
    servo_set_deg(90);
#if USE_LCD
    lcd_init();
    lcd_line(0, "PS5 FIRE TRUCK");
    lcd_line(1, "G18  console v1");
#endif
    rec_n = ee_read(0);
    if (rec_n > REC_MAX_SEG) rec_n = 0;  // 新晶片 EEPROM 是 0xFF
    __delay_ms(300);
    uart_puts("PIC console ready\r\n");

    while (1) {
        now = millis();

        /* ---------- 感測器：每 25 ms 輪流讀 AN0 AN2 AN4（火焰另外常讀） ---------- */
        if ((uint16_t)(now - t_adc) >= 25) {
            t_adc = now;
            a_flame = adc_read(1);
            switch (adc_ch) {
            case 0: temp_c = (uint16_t)((uint32_t)adc_read(0) * 500 / 1023); break;
            case 1: batt_mv = (uint16_t)((uint32_t)adc_read(2) * 15000 / 1023); break; // ×5V×3
            default: a_ldr = adc_read(4); break;
            }
            adc_ch = (uint8_t)((adc_ch + 1) % 3);

            /* 火焰判斷：連續 3 次超過門檻才算，避免閃一下就警報 */
#if USE_FLAME
  #if FLAME_LOW_IS_FIRE
            if (a_flame < FLAME_TH) { if (fire_cnt < 3) fire_cnt++; } else fire_cnt = 0;
  #else
            if (a_flame > FLAME_TH) { if (fire_cnt < 3) fire_cnt++; } else fire_cnt = 0;
  #endif
#endif
            fire = (fire_cnt >= 3);
            if (fire) t_fire_seen = now;
        }
        batt_low = USE_BATT ? (batt_mv < BATT_LOW_MV) : 0;

        /* ---------- 大燈：暗就亮，有遲滯 ---------- */
#if USE_LDR
        if (a_ldr < LDR_ON_ADC) lamp = 1;
        else if (a_ldr > LDR_OFF_ADC) lamp = 0;
#endif
        HEADLIGHT = lamp;

        /* ---------- 噴水指示：有火就開，火消失再多開 3 秒 ---------- */
        if (fire) { t_spray = now; spray_on = 1; }
        else if (spray_on && (uint16_t)(now - t_spray) >= SPRAY_HOLD_MS) spray_on = 0;
        SPRAY = spray_on;

#if USE_SONAR
        if ((uint16_t)(now - t_sonar) >= 100) { t_sonar = now; dist_cm = sonar_cm(); }   // 每 0.1 秒量一次
#endif
        /* ---------- 讀手把 ---------- */
        if (rx_new) {
            int8_t  nx, ny, nrx;
            uint8_t nf1, nf2;
            INTCONbits.GIE = 0;
            nx = rx_x; ny = rx_y; nrx = rx_rx; nf1 = rx_f1; nf2 = rx_f2; rx_new = 0;
            INTCONbits.GIE = 1;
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
        INTCONbits.GIE = 0; linked = (rx_watchdog_ms != 0); INTCONbits.GIE = 1;
        if (!linked) { bench_ready = 0; f1 = f2 = q_f1 = q_f2 = 0; }
        linked = linked && (f1 & F_CONNECTED);
        unlocked = linked && (f2 & F2_UNLOCK);
        ctrl     = unlocked;                     // 只有解鎖後才能操作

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
#if !USE_LDR
        if (pr2 & F2_R3) lamp ^= 1;              // 沒接光敏：按 R3 開關大燈
#endif
        if ((pr1 & F_R1) && gear < 2) { gear++; beeps = (uint8_t)((gear + 1) * 2); t_beep = now; }
        if ((pr1 & F_L1) && gear > 0) { gear--; beeps = (uint8_t)((gear + 1) * 2); t_beep = now; }
        if (pr1 & F_CIRCLE) leds ^= 0x01;
        if (pr1 & F_CROSS)  leds ^= 0x02;
        if (pr1 & F_LEFT)   leds ^= 0x04;
        if (pr1 & F_RIGHT)  leds ^= 0x08;

        if (pr2 & F2_SQUARE) {                   // 巡邏 開／關
            if (mode == MODE_MAN) { mode = MODE_PATROL; target = ANG_MIN; scan_dir = 1; best_val = 1023; t_scan = now; }
            else { mode = MODE_MAN; target = 90; }
        }
        if (pr2 & F2_R3) { mode = MODE_MAN; target = 90; }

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

        /* ---------- 左搖桿 → 左右輸出 ---------- */
        fwd  = Y_INVERT ? -y : y;
        turn = TURN_INVERT ? -x : x;
        if (fire && fwd > 0) fwd = 0;            // 有火：不能往前
        if (!bench_ready || !ctrl) { fwd = 0; turn = 0; }
        l = clamp100(fwd + turn);
        r = clamp100(fwd - turn);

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

#if USE_SONAR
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
        if (l_sign != 0 && sign(l) != 0 && sign(l) != l_sign) t_brake_l = now;
        if (r_sign != 0 && sign(r) != 0 && sign(r) != r_sign) t_brake_r = now;
        l_sign = sign(l);  r_sign = sign(r);
#if USE_MOTOR
        DRV_SLP = (ctrl && bench_ready) ? 1 : 0;
#endif
        motor_set(0, (ctrl && (uint16_t)(now - t_brake_l) >= SWITCH_BRAKE_MS) ? l : 0, gear_max[gear], now);
        motor_set(1, (ctrl && (uint16_t)(now - t_brake_r) >= SWITCH_BRAKE_MS) ? r : 0, gear_max[gear], now);

        /* ---------- 雲台 ---------- */
        if (ctrl && iabs(rx) > 10) {             // 右搖桿：手動，蓋過巡邏
            mode = MODE_MAN;
            target = 90 - (int16_t)rx * 60 / 100;   // 往右推 → 往右轉（方向反了就把 - 改 +）
        }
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
        if ((uint16_t)(now - t_servo) >= 20) {   // 每 20 ms 最多轉 ANG_SLEW 度
            t_servo = now;
            if (target < ANG_MIN) target = ANG_MIN;
            if (target > ANG_MAX) target = ANG_MAX;
            if (mode == MODE_PATROL) ang = target;             // 巡邏一步一步跳
            else if (ang < target) ang = (ang + ANG_SLEW < target) ? ang + ANG_SLEW : target;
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
            LED1 = (leds & 0x01) ? 1 : 0;
            LED2 = (leds & 0x02) ? 1 : 0;
            LED3 = (leds & 0x04) ? 1 : 0;
            LED4 = (leds & 0x08) ? 1 : 0;
        }

        /* ---------- 手把燈條與震動 ---------- */
        if (linked) {
            if (!unlocked)               pad_lightbar(160, 0, 255);   // 紫：等刷卡
            else if (fire)               pad_lightbar(255, 0, 0);
            else if (batt_low) {
                pad_lightbar(255, 200, 0);
                if ((uint16_t)(now - t_batt) >= BATT_RUMBLE_MS) { t_batt = now; pad_rumble(300); }
            }
            else if (siren)              { if ((now / 400) & 1) pad_lightbar(255, 0, 0); else pad_lightbar(0, 0, 255); }
            else if (mode != MODE_MAN)   pad_lightbar(200, 0, 200);   // 巡邏：粉紫
            else if (rec == REC_ON)      pad_lightbar(255, 255, 255); // 錄製：白
            else if (rec == REC_PLAY)    pad_lightbar(0, 255, 0);     // 回放：綠
            else                         pad_lightbar(0, 0, 255);
        }

        /* ---------- LCD ---------- */
#if USE_LCD
        if ((uint16_t)(now - t_lcd) >= LCD_MS) {
            char *p = line;
            uint8_t i;
            t_lcd = now;
            for (i = 0; i < 16; i++) line[i] = ' ';
            line[16] = 0;
            if (!linked)        { p = put_str(p, "NO PAD"); }
            else if (!unlocked) { p = put_str(p, "LOCKED tap card"); }
            else {
                *p++ = 'G'; *p++ = (char)('1' + gear); p++;
                p = put_str(p, siren ? "SIR " : "    ");
                p = put_str(p, rec == REC_ON ? "REC" : rec == REC_PLAY ? "PLY" :
                               mode == MODE_PATROL ? "PAT" : mode == MODE_AIM ? "AIM" : "MAN");
                p++;
                p = put_str(p, fire ? "FIRE!" : lamp ? "LAMP" : "");
            }
            lcd_line(0, line);

            for (i = 0; i < 16; i++) line[i] = ' ';
            line[0] = 'F'; put_num(line + 1, (int16_t)a_flame, 4);
            line[6] = 'A'; put_num(line + 7, ang, 3);
            put_num(line + 11, (int16_t)(batt_mv / 1000), 2);
            line[13] = '.'; line[14] = (char)('0' + (batt_mv / 100) % 10); line[15] = 'V';
            lcd_line(1, line);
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
            uart_kv("g", gear + 1);
            uart_kv("l", l);
            uart_kv("r", r);
            uart_kv("fl", (int16_t)a_flame);
            uart_kv("fi", fire);
            uart_kv("ag", ang);
            /* 未啟用電池監測，試車時縮短輸出 */
            /* 未啟用光敏感測 */
            uart_kv("hl", lamp);
            uart_kv("rc", rec);
            uart_kv("rn", rec_n);
            uart_kv("t", (int16_t)temp_c);
            uart_kv("bad", (int16_t)(rx_bad & 0x7FFF));
            uart_kv("d", (int16_t)dist_cm);
            uart_kv("rad", radar);
            uart_kv("arm", bench_ready);
            uart_kv("stop", reverse_blocked);
            uart_puts("\n");
        }
    }
}
