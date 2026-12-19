from pathlib import Path
import tempfile
import subprocess

s = (Path(__file__).resolve().parents[1] / "ps5_lab.X/main.c").read_text()


def part(a, b):
    return s[s.index(a) : s.index(b, s.index(a))]


t = (
    """#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
static int buzz;
static void pad_rumble(int16_t ms){ assert(ms==200); buzz++; }
static char display[2][17];
static void lcd_line(uint8_t row,const char *s){assert(strlen(s)==16);memcpy(display[row],s,17);}
"""
    + part("#define USE_MOTOR", "#define Y_INVERT")
    + part("#define SPRAY_HOLD_MS", "#define BATT_LOW_MV")
    + part("#define F_CONNECTED", "#define NFC_BEEP_MS")
    + part("enum { KEY_WAIT_RELEASE", "/* ================= ISR")
    + part("#define LDR_ON_ADC", "#define REC_TICK_MS")
    + part("#define MODE_MAN", "#define REC_IDLE")
    + part("static void put_num", "/* ================= 馬達（USE_MOTOR")
    + """
#define pump_key_next(k,f1,f2) key_next(k,f1,f2,F2_UP)
static struct { uint8_t GIEL; } INTCONbits;
static uint16_t millis(void){return 0;}
static volatile uint16_t rx_bad;
"""
    + part("enum { LINK_WAIT", "#endif")
    + part("static void link_line", "#endif")
    + """
static char line[17];
static int linked,unlocked,fire,pump,front_hold,front_ir,reverse_blocked,gear=2,mode,siren,dist_cm,lamp,a_ldr;
static void screen(void){
"""
    + part("            char *p = line;", "            lcd_line(1, line);").replace(
        "            t_lcd = now;", ""
    )
    + """
lcd_line(1,line);
}
int main(void){
 uint8_t state=0,hold=0;
 int16_t l=100,r=70;
 for(int i=1;i<=3;i++) { state=update_lamp(110,state); assert(state==(i==3));}
 assert(update_lamp(255,state)==1);
 for(int i=1;i<=3;i++) { state=update_lamp(800,state); assert(state==(i!=3));}
 assert(front_guard(1,65530,0,&l,&r,&hold) && hold && l==0 && r==0 && buzz==1);
 l=-40;r=-40;
 assert(front_guard(1,65531,0,&l,&r,&hold) && l==-40 && r==-40);
 l=100;r=100;
 assert(front_guard(0,50,0,&l,&r,&hold) && !l && !r && buzz==1);
 l=85;r=85;
 assert(!front_guard(0,145,0,&l,&r,&hold) && hold && !l && !r);
 assert(!front_guard(0,160,1,&l,&r,&hold) && !hold);
 l=r=88;
 assert(!front_guard(0,220,0,&l,&r,&hold) && l==88 && r==88);
 a_ldr=1023;screen();assert(!strncmp(display[0],"NO PAD",6));assert(!strcmp(display[1],"L1023 IR:0 OFF  "));
 linked=1;screen();assert(!strncmp(display[0],"LOCKED TAP CARD",15));
 unlocked=1;lamp=1;front_ir=1;front_hold=1;screen();
 assert(!strncmp(display[0],"FRONT STOP",10));assert(!strcmp(display[1],"L1023 IR:1 ON   "));
 front_ir=0;screen();assert(!strncmp(display[0],"CENTER STICK",12));
 front_hold=0;dist_cm=998;screen();assert(!strncmp(display[0],"G3 MAN R:998cm",14));
 reverse_blocked=1;screen();assert(!strncmp(display[0],"REAR STOP",9));
 mode=MODE_PATROL;siren=1;reverse_blocked=0;screen();assert(!strcmp(display[0],"G3 PAT SIREN    "));
 mode=MODE_MAN;siren=0;screen();assert(!strncmp(display[0],"G3 MAN R:998cm",14));
 uint8_t k = KEY_WAIT_RELEASE, held = F2_UNLOCK | F2_UP;
 assert(pump_mode(0,0,1,k)==PUMP_OFF);
 k=pump_key_next(k,F_CONNECTED,held);
 assert(pump_key_next(k,F_CONNECTED,held)==KEY_WAIT_RELEASE);
 k=pump_key_next(k,F_CONNECTED,F2_UNLOCK);
 k=pump_key_next(k,F_CONNECTED,held);
 assert(k==KEY_PENDING && pump_mode(50,0,1,k)==PUMP_OFF);
 assert(pump_key_next(k,F_CONNECTED,F2_UNLOCK)==KEY_READY);
 k=pump_key_next(k,F_CONNECTED | F_TRIANGLE,held);
 assert(k==KEY_HELD && pump_key_next(k,F_CONNECTED,held)==KEY_HELD);
 assert(pump_mode(60,0,0,k)==PUMP_OFF);
 assert(pump_key_next(k,0,held)==KEY_WAIT_RELEASE);
 assert(pump_key_next(k,F_CONNECTED,F2_UP)==KEY_WAIT_RELEASE);
 pump=pump_mode(70,0,1,k); assert(pump==PUMP_MANUAL);
 screen();assert(!strcmp(display[0],"MANUAL PUMP ON  "));
 assert(pump_mode(90,0,1,pump_key_next(k,F_CONNECTED,F2_UNLOCK))==PUMP_OFF);
 fire=1; pump=pump_mode(65000,fire,1,k);assert(pump==PUMP_AUTO);
 screen();assert(!strncmp(display[0],"FIRE! PUMP ON",13));
 assert(pump_mode(65500,1,0,KEY_WAIT_RELEASE)==PUMP_AUTO);
 fire=0; pump=pump_mode(2963,fire,0,KEY_WAIT_RELEASE);assert(pump==PUMP_AUTO);
 screen();assert(!strncmp(display[0],"PUMP ON",7));
 assert(pump_mode(2964,0,1,k)==PUMP_MANUAL);
 assert(pump_mode(2965,0,0,KEY_WAIT_RELEASE)==PUMP_OFF);
 assert(pump_mode(65500,0,0,KEY_WAIT_RELEASE)==PUMP_OFF);
 for(int mask=0;mask<256;mask++){
  linked=mask&1; unlocked=mask&2; front_ir=mask&4; front_hold=mask&8;lamp=mask&16;siren=mask&32;reverse_blocked=mask&64;pump=(mask&128)?PUMP_AUTO:PUMP_OFF;
  for(a_ldr=0;a_ldr<=1023;a_ldr++)screen();
 }
 puts("PASS manual/auto pump, LDR hysteresis, 100ms IR latch, neutral/reverse, rollover, LCD 262144 states");
}
"""
)
with tempfile.TemporaryDirectory() as folder:
    Path(folder, "test.c").write_text(t)
    subprocess.run(
        ["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "test.c", "-o", "test"],
        cwd=folder,
        check=True,
    )
    subprocess.run(["./test"], cwd=folder, check=True)
