#include <assert.h>
#include <stdio.h>
#define main pic_main
#include "../ps5_lab.X/main.c"
#undef main
volatile bits_t IPR1bits,IPR2bits,INTCONbits,PIR1bits,PIR2bits,PIE1bits,PIE2bits,RCSTAbits,OSCCONbits,ADCON0bits,TXSTAbits,BAUDCONbits,RCONbits,EECON1bits,LATBbits,LATCbits,LATDbits,LATEbits,TRISBbits,PORTBbits,PORTCbits,INTCON2bits;
volatile uint8_t TMR0L,TMR1H,TMR1L,TMR3H,TMR3L,RCREG,ADCON0,ADCON1,ADCON2,TRISA,TRISB,TRISC,TRISD,TRISE,LATA,LATB,LATC,LATD,LATE,PR2,CCPR1L,CCPR2L,CCP1CON,CCP2CON,TMR2,T2CON,T1CON,T3CON,SPBRGH,SPBRG,T0CON,TXREG,ADRESH,ADRESL,EEADR,EEDATA,EECON2;
static void frame(uint8_t f1,uint8_t f2,uint8_t bad) {
    uint8_t bytes[]={0xaa,0,0,0,f1,f2,(uint8_t)(f1^f2^bad)};
    PIR1bits.RCIF=1;
    for(int i=0;i<7;i++){RCREG=bytes[i];isr();}
    PIR1bits.RCIF=0;
}
static void tick(int n){while(n-->0){INTCONbits.TMR0IF=1;isr();}}
static unsigned servo_edge(void) {
    PIR1bits.TMR1IF=1;
    servo_isr();
    assert(!PIR1bits.TMR1IF);
    return 65536u-((unsigned)TMR1H*256u+TMR1L);
}
static void test_servo(void) {
    init();
    assert(RCONbits.IPEN && INTCONbits.GIEH && INTCONbits.GIEL && IPR1bits.TMR1IP);
    assert(!IPR1bits.RCIP && !IPR2bits.TMR3IP && !INTCON2bits.TMR0IP);
    for(int i=0;i<1000;i++){
        servo_set_deg(90);
        assert(servo_edge()==1456 && SERVO_PIN);
        tick(1);
        assert(servo_edge()==18544 && !SERVO_PIN);
    }
    for(int deg=0;deg<=180;deg++){
        servo_set_deg(deg);
        int angle=deg<30?30:(deg>150?150:deg);
        unsigned width=servo_edge();
        assert(SERVO_PIN && width==(unsigned)(1456+10*(angle-90)));
        /* 脈衝中途換角度，本幀仍使用原來的高電位時間。 */
        servo_set_deg(90);
        PIR1bits.TMR1IF=1;
        PIR2bits.TMR3IF=1;
        tick(1);
        assert(PIR1bits.TMR1IF && SERVO_PIN && !PIR2bits.TMR3IF);
        assert(servo_edge()+width==20000 && !SERVO_PIN);
    }
    puts("PASS SG90 priority, 1000 center frames, angle bounds and mid-frame updates");
}
/* 每 20 ms 送一包，直接驗證 ISD1820 REC 腳。 */
static void circle_must_stay_off(void) {
    for (int i=0; i<60; ++i) {
        frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,0);
        tick(20);
        assert(!LATEbits.LATE0);
    }
}
static void start_recording(void) {
    frame(F_CONNECTED,F2_UNLOCK,0);
    frame(F_CONNECTED,F2_UNLOCK,0);
    for (int i=0; i<50; ++i) {
        frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,0);
        assert(rx_f1==F_CONNECTED && !LATEbits.LATE0);
        tick(20);
    }
    /* 到一秒仍要等下一包有效的 ○，不能靠計時器或壞封包開始。 */
    assert(!LATEbits.LATE0);
    frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,1);
    assert(!LATEbits.LATE0);
    frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,0);
    assert(LATEbits.LATE0 && !VOICE_PLAY);
}
static void test_recording(void) {
    frame(F_CONNECTED,0,0);
    circle_must_stay_off();  /* 按住 ○ 解鎖 */
    frame(F_CONNECTED,F2_UNLOCK,0);
    for (int i=0; i<49; ++i) {
        frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,0);
        tick(20);
    }
    frame(F_CONNECTED,F2_UNLOCK,0);
    tick(20);
    assert(!LATEbits.LATE0);
    start_recording();
    tick(20);
    frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,0);
    assert(LATEbits.LATE0);
    frame(F_CONNECTED,F2_UNLOCK,0);
    assert(!LATEbits.LATE0);
    start_recording();
    frame(F_CONNECTED,0,0);
    assert(!LATEbits.LATE0);
    circle_must_stay_off();
    start_recording();
    frame(0,0,0);
    assert(!LATEbits.LATE0);
    circle_must_stay_off();  /* 按住 ○ 重連 */
    start_recording();
    tick(99);
    frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK,1);
    assert(LATEbits.LATE0);
    tick(2);
    assert(!LATEbits.LATE0);
    circle_must_stay_off();
    const uint8_t cancel[] = {F2_UP,F2_DOWN,F2_SQUARE};
    for (unsigned i=0; i<sizeof(cancel); ++i) {
        start_recording();
        frame(F_CONNECTED|F_CIRCLE,F2_UNLOCK|cancel[i],0);
        assert(!LATEbits.LATE0);
        circle_must_stay_off();
    }
    /* 放開後 ↓ 仍可獨立播放一次。 */
    frame(F_CONNECTED,F2_UNLOCK,0);
    uint8_t before=voice_count;
    frame(F_CONNECTED,F2_UNLOCK|F2_DOWN,0);
    frame(F_CONNECTED,F2_UNLOCK|F2_DOWN,0);
    assert(VOICE_PLAY && !LATEbits.LATE0 && voice_count==before+1);
    tick(80);
    assert(!VOICE_PLAY && !LATEbits.LATE0);
    puts("PASS REC circle 1000 ms, release, lock, reconnect, 100 ms timeout, conflicts and PLAYE");
}
int main(void) {
    test_servo();
    /* ○ 獨立處理，其餘空鍵仍不影響 △、換檔、R3 和連線。 */
    for (int f=0;f<=255;f++) {
        frame((uint8_t)f,F2_R3,0);
        assert(rx_f1==(f & ~(F_CIRCLE|F_CROSS|F_LEFT|F_RIGHT)));
        assert(rx_f2==F2_R3);
    }
    const uint8_t hold=F2_UNLOCK|F2_UP;
    frame(1,hold,0);frame(1,hold,0);assert(pump_key==KEY_WAIT_RELEASE);
    frame(1,F2_UNLOCK,0);frame(1,hold,1);assert(rx_bad==1 && pump_key==KEY_READY);
    frame(1,hold,0);assert(pump_key==KEY_PENDING);
    frame(1,hold,0);assert(pump_key==KEY_HELD && !(rx_f2 & F2_UP));
    tick(499);assert(pump_key==KEY_HELD);tick(1);assert(pump_key==KEY_WAIT_RELEASE);
    frame(1,hold,0);frame(1,hold,0);assert(pump_key==KEY_WAIT_RELEASE);
    frame(1,F2_UNLOCK,0);frame(1,hold,0);frame(1,hold,0);assert(pump_key==KEY_HELD);
    frame(1,0,0);assert(pump_key==KEY_WAIT_RELEASE);
    frame(1,F2_UNLOCK,0);frame(1,hold,0);frame(1,hold,0);
    frame(1,F2_UNLOCK,0);assert(pump_key==KEY_READY);
    frame(1,hold,0);frame(1,hold,0);frame(0,0,0);assert(pump_key==KEY_WAIT_RELEASE);
    /* 按住 ↓ 解鎖不播放，要先放開。無效封包不能觸發。 */
    const uint8_t down = F2_UNLOCK | F2_DOWN;
    frame(1,down,0); frame(1,down,0);
    assert(!VOICE_PLAY && !voice_count);
    frame(1,F2_UNLOCK,0); frame(1,down,1); frame(1,down,0);
    assert(!VOICE_PLAY && !voice_count);
    frame(1|F_TRIANGLE,down|F2_SQUARE,0);
    assert(VOICE_PLAY && voice_count==1 && pump_key==KEY_READY);
    assert(rx_f2==(F2_UNLOCK|F2_SQUARE) && rx_f1==(F_CONNECTED|F_TRIANGLE));
    tick(79); assert(VOICE_PLAY); tick(1); assert(!VOICE_PLAY);
    for (int i=0;i<50;i++) {frame(1,down,0);tick(20);}
    assert(!VOICE_PLAY && voice_count==1);
    frame(1,F2_UNLOCK,0); frame(1,down,0); frame(1,down,0);
    assert(VOICE_PLAY && voice_count==2);
    tick(500); frame(1,down,0); frame(1,down,0);
    assert(!VOICE_PLAY && voice_count==2);
    frame(1,F2_UNLOCK,0); frame(1,0,0); frame(1,down,0); frame(1,down,0);
    assert(!VOICE_PLAY && voice_count==2);
    frame(1,F2_UNLOCK,0); frame(0,0,0); frame(1,down,0); frame(1,down,0);
    assert(!VOICE_PLAY && voice_count==2);
    frame(1,F2_UNLOCK,0); frame(1,hold,0); frame(1,hold,0);
    assert(pump_key==KEY_HELD && !VOICE_PLAY && voice_count==2);
    /* 只在主程式真的發出手動噴水命令時播放。 */
    pump_output(pump_mode(100,0,1,pump_key));
    assert(SPRAY && VOICE_PLAY && voice_count==3 && INTCONbits.GIEL);
    for(int i=0;i<100;i++){
        frame(1,hold,0); tick(20);
        pump_output(pump_mode(120+20*i,0,1,pump_key));
    }
    assert(SPRAY && !VOICE_PLAY && voice_count==3);
    pump_output(pump_mode(2150,1,1,pump_key));
    pump_output(pump_mode(5150,0,1,pump_key));
    assert(SPRAY && !VOICE_PLAY && voice_count==3);
    frame(1,F2_UNLOCK,0);
    pump_output(pump_mode(5170,0,1,pump_key));
    assert(!SPRAY);
    frame(1,hold,0); frame(1,hold,0);
    pump_output(pump_mode(5210,0,1,pump_key));
    assert(SPRAY && VOICE_PLAY && voice_count==4);
    frame(1,0,0); pump_output(pump_mode(5230,0,0,pump_key));
    assert(!SPRAY && VOICE_PLAY);
    tick(80); pump_output(pump_mode(5310,1,0,pump_key));
    assert(SPRAY && !VOICE_PLAY && voice_count==4);
    pump_output(pump_mode(8310,0,0,pump_key));
    assert(!SPRAY && !VOICE_PLAY && voice_count==4);
    puts("PASS manual pump voice: hold, release, restart, lock, automatic takeover and fire-only");
    puts("PASS PLAYE 80ms, held/released, no replay, simultaneous square/triangle, lock, watchdog");
    puts("PASS 7-byte UART ISR, invalid checksum, release, lock, link loss, 500 ms watchdog, rearm");
    test_recording();
}
