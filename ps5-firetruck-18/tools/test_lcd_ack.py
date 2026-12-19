"""以模擬 I2C 背板測試 LCD 寫入未確認時會在下次畫面更新重試。"""
from pathlib import Path
import subprocess,tempfile
src=(Path(__file__).resolve().parents[1]/'ps5_lab.X/main.c').read_text()
c=r'''
#include <stdint.h>
#include <assert.h>
#define USE_SCAN 1
#define LCD_BL 8
#define LCD_EN 4
#define LCD_RSB 1
#define __delay_us(x)
static uint8_t lcd_addr=0x27;
static unsigned n,fail;
static void i2c_start(void){}
static void i2c_stop(void){}
static uint8_t i2c_write(uint8_t x){(void)x;return ++n!=fail;}
'''
c+=src[src.index('static uint8_t lcd_send('):src.index('static void lcd_nibble_raw(')]
a=src.index('static void lcd_line(')
c+=src[a:src.index('\n}',a)+2]
c+=r'''
int main(void){
    lcd_line(0,"SLOW 30/55/80");assert(n==85);
    lcd_line(0,"SLOW 30/55/80");assert(n==85);
    fail=n+1;lcd_line(1,"PS5 FIRE TRUCK");assert(n==90);
    lcd_line(1,"PS5 FIRE TRUCK");assert(n==175);
    fail=n+8;lcd_line(0,"NO PAD");assert(n==185);
    lcd_line(0,"NO PAD");assert(n>185);
    unsigned last=n;lcd_line(0,"NO PAD");assert(n==last);
    lcd_line(0,"G2 MAN");assert(n>last);
}
'''
with tempfile.TemporaryDirectory() as folder:
    p=Path(folder)/'main.c'
    p.write_text(c)
    subprocess.run(['cc','-std=c99',str(p),'-o',folder+'/test'],check=True)
    subprocess.run([folder+'/test'],check=True)
print('PASS LCD startup, address NACK, data NACK, retry and cached rows')
