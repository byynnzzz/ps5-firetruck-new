"""以桌上模擬暫存器、20 ms 的手把封包實跑 PIC 主迴圈，絕不連接硬體。"""
from pathlib import Path
import subprocess
import re
import tempfile

tools = Path(__file__).resolve().parent
code = (tools.parent / "ps5_lab.X" / "main.c").read_text()
mock = (tools / "test_uart_keys.c").read_text().split("static unsigned servo_edge")[0]
mock = mock.replace('#include "../ps5_lab.X/main.c"', '#include "main.c"')

# 只替換周邊讀寫。計時、有效封包、命令仲裁、角度移動、路徑及馬達輸出均執行原碼。
def stub(name, body):
    global code
    begin = code.index("{", code.index(" " + name + "("))
    end = code.index("\n}", begin)
    code = code[:begin] + "{ " + body + code[end:]


stub("adc_read", "return ch==1 ? sim_adc : 500;")
stub("sonar_cm", "return sim_cm;")
stub("ee_read", "return eeprom[a];")
stub("ee_write", "eeprom[a]=d; writes++;")
stub("uart_putc", "(void)c;")
code = """#include <stdint.h>
static uint16_t sim_adc=950, sim_cm=999;
static uint8_t eeprom[256];
static int writes;
static int simulate(int mode, int angle);
""" + code
before, after = code.split("void main(void)",1)
after, n = re.subn(r'while\s*\(1\)\s*\{', 'while (simulate(mode,ang)) {', after, count=1)
assert n
code = before + "void main(void)" + after

driver = mock + r"""
#include <stdlib.h>
enum {EMPTY, NEAR, FAR, PERSIST, LOCK, LINK, SHORT, LONGSTOP, RESET, LIMIT,
      STICK, OBSTACLE, HOME_BLOCK, WALLS, TIMEOUT, FULL_TRIP, STUCK_KEY, POST_FAIL, OLD_FIRE};
static unsigned scenario, cycle, water, drive, requested, visits, seen, lost;
static int last=-1;
#define SAW(x) (seen & (1u<<(x)))

static void axis(void) {
    uint8_t b[]={0xaa,21,0,0,F_CONNECTED,F2_UNLOCK,21^F_CONNECTED^F2_UNLOCK};
    PIR1bits.RCIF=1;
    for(int i=0;i<7;i++){RCREG=b[i];isr();}
    PIR1bits.RCIF=0;
}

static int simulate(int mode, int angle) {
    static int after_event;
    assert(++cycle<7000);
    if(after_event) {
        assert(!auto_state && !SPRAY && wait_clear);
        if(++after_event>180) return 0;
        sim_adc=180;
        frame(F_CONNECTED,F2_UNLOCK,0); tick(20);
        return 1;
    }
    if(scenario==OLD_FIRE && cycle==44) assert(SPRAY);
    PORTBbits.RB5=1;
    uint8_t button=F2_UNLOCK;
    if(scenario==STUCK_KEY){
        if(cycle<64) button|=F2_SQUARE;
        if(cycle==70){assert(!auto_state && mode==MODE_MAN);return 0;}
    }else if(scenario==SHORT){
        if(cycle>=6 && cycle<=12) button|=F2_SQUARE;
        if(cycle==20){assert(mode==MODE_PATROL && auto_state==AS_OFF); return 0;}
    }else if(cycle>=6 && cycle<=50) button|=F2_SQUARE;
    if(auto_state){
        requested+=!!(auto_l||auto_r);
        drive+=!!(CCPR1L||CCPR2L);
        water+=!!SPRAY;
        assert(!SPRAY || (!CCPR1L && !CCPR2L && !DRV_SLP));
        if(AUTO_DRY_RUN) assert(!SPRAY && !DRV_SLP && !CCPR1L && !CCPR2L);
        if(last!=auto_state){
            last=auto_state;
            seen |= 1u<<auto_state;
            if(auto_state==AS_SCAN) visits++;
        }
        if(scenario==OLD_FIRE && cycle>55) button|=F2_R3;
        if(scenario==LIMIT && cycle>=55) elapsed_total=AUTO_MAX_MS-1;
        if(scenario==OBSTACLE && auto_state==AS_MOVE) PORTBbits.RB5=0;
        if(scenario==HOME_BLOCK && auto_state==AS_HOME_DRIVE) PORTBbits.RB5=0;
        if(scenario==LONGSTOP && cycle>55) button|=F2_SQUARE;
        if(scenario==RESET && cycle>=55) button|=F2_R3;
        if(scenario==LOCK && cycle>=55) button=0;
        if(scenario==STICK && auto_water){
            axis(); assert(!SPRAY && !DRV_SLP && auto_cancel);
            tick(20); return 1;
        }
        if((scenario==LINK && auto_water) || (scenario==TIMEOUT && auto_state==AS_MOVE && auto_l>0)){
            lost+=20;
            tick(20);
            if(lost>=AUTO_LINK_MS) assert(!SPRAY && !DRV_SLP && auto_cancel);
            return 1;
        }
    } else if(event_id){
        assert(!auto_active_run && !motion && !auto_water && !SPRAY && !DRV_SLP);
        assert(!CCPR1L && !CCPR2L && auto_target==90);
        if(scenario==POST_FAIL || scenario==OLD_FIRE) {
            /* 完成後繼續送出有效封包及持續火警，檢查不會自行重啟水泵。 */
            assert(event_id==(scenario==POST_FAIL?AS_FAIL:AS_ABORT));
            after_event=1; sim_adc=180;
            frame(F_CONNECTED,F2_UNLOCK,0);tick(20);
            return 1;
        }
        return 0;
    }
    if(scenario==FULL_TRIP) sim_cm=(uint16_t)(60+(head==90?pos_y:pos_x));
    if(scenario==WALLS) sim_cm=60;
    sim_adc=(scenario==OLD_FIRE || (scenario==POST_FAIL && angle==90)) ? 180 : 950;
    if(scenario==NEAR || scenario==PERSIST || scenario==LINK || scenario==STICK || scenario==WALLS)
        if(angle==90 && (scenario==PERSIST || auto_state!=AS_VERIFY)) sim_adc=420;
    if((scenario==FAR || scenario==HOME_BLOCK) && angle==90){
        if(auto_state==AS_START_SCAN1) sim_adc=830;
        if(auto_state==AS_RESCAN) sim_adc=490;
    }
    frame(F_CONNECTED,button,0);
    tick(20);
    return 1;
}
int main(int argc,char **argv) {
    assert(argc==2);
    scenario=atoi(argv[1]);
    /* 刻意讓 16 位元毫秒時鐘在搜尋途中繞回。 */
    ms_ticks=59000;
    assert(isqrt32(10000)==100 && isqrt32(0xffffffffu)==65535);
    for(int a=0;a<360;a++){
        int b=atan2_deg(sin_q8(a),cos_q8(a));
        assert(iabs(wrap180(b-a))<=1);
    }
    pic_main();
    printf("dry=%u scenario=%u result=%u stations=%u sprays=%u ticks=%u\n",
           (unsigned)AUTO_DRY_RUN,scenario,event_id,station,spray_cnt,cycle);
    if(AUTO_DRY_RUN) assert(!writes && !water && !drive);
    assert(ramp_step(0,100,65000)==RAMP_MIN);
    assert(ramp_step(0,100,65019)==RAMP_MIN);
    assert(ramp_step(0,100,65020)==RAMP_MIN+RAMP_STEP);
    assert(!ramp_step(0,-100,65021));
    assert(!ramp_step(0,-100,65060));
    assert(ramp_step(0,-100,65061)==-RAMP_MIN);
    assert(!ramp_step(0,0,65062));
    /* 一次脈衝到期時，即使主迴圈沒跑也須停下，不會留下高電位。 */
    limit_pulse(40); DRV_SLP=1; SPRAY=1; CCP1CON=CCP2CON=12;
    tick(39);assert(DRV_SLP && SPRAY);tick(1);
    assert(!DRV_SLP && !SPRAY && !CCP1CON && !CCP2CON && pulse_done);

    switch(scenario){
    case OLD_FIRE: case POST_FAIL: assert(!event_id && !SPRAY && wait_clear); break;
    case FULL_TRIP:
        assert(event_id==AS_NOTFOUND && station==12 && visits==12);
        assert(SAW(AS_GOTO_CENTER) && SAW(AS_HOME_FIX_Y) && head==0);
        assert(!no_wall && iabs(pos_x)<5 && iabs(pos_y)<5);
        break;
    case EMPTY:
        assert(event_id==AS_NOTFOUND && station==12 && visits==12 && leg==6);
        assert(SAW(AS_START_TURN) && SAW(AS_START_SCAN2) && SAW(AS_TURN90));
        assert(SAW(AS_HOME_TURN) && SAW(AS_HOME_DRIVE) && no_wall);
        assert(head==0 && iabs(pos_x)<5 && iabs(pos_y)<5 && requested);
        if(!AUTO_DRY_RUN) assert(drive);
        break;
    case NEAR: case FAR: case WALLS:
        assert(event_id==AS_HOME_DONE && spray_cnt==1 && SAW(AS_VERIFY));
        if(!AUTO_DRY_RUN) assert(water==AUTO_SPRAY_MS/20);
        if(scenario==FAR) assert(SAW(AS_APPROACH) && SAW(AS_RESCAN) && SAW(AS_HOME_TURN));
        if(scenario==WALLS){
            assert(SAW(AS_GOTO_CENTER) && SAW(AS_HOME_FIX_X) && SAW(AS_HOME_FIX_Y));
            if(!AUTO_DRY_RUN) {
                assert(writes && eeprom[248]==0x5a);
                for(int i=0;i<248;i++) assert(!eeprom[i]);
                int saved=writes;
                learn_save(); assert(writes==saved);
                speed_x10=WALL_V0+1;
                learn_save(); speed_x10=0; learn_load(); assert(speed_x10==WALL_V0+1);
                eeprom[255]^=1;
                learn_load(); assert(speed_x10==WALL_V0);
            }
        }
        break;
    case PERSIST: assert(event_id==AS_FAIL && spray_cnt==SPRAY_MAX_TRIES); break;
    case OBSTACLE: case HOME_BLOCK: assert((event_id==AS_FAIL || event_id==AS_ABORT) && !auto_l && !auto_r); break;
    case SHORT: case STUCK_KEY: assert(!seen);break;
    case LIMIT: assert(event_id==AS_NOTFOUND && !spray_cnt); break;
    case TIMEOUT: case LINK: assert(lost>0 && lost<=100); /* fall through */
    default: assert(event_id==AS_ABORT && !auto_l && !auto_r);
    }
    return 0;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    (path / "main.c").write_text(code)
    (path / "sim.c").write_text(driver)
    for dry in (1,0):
        subprocess.run(["cc","-std=c99","-Wno-unknown-pragmas",f"-DAUTO_DRY_RUN={dry}",
                        "-I", str(tools/"mock_pic"),"sim.c","-o","sim"],cwd=tmp,check=True)
        for test in range(19):
            subprocess.run(["./sim",str(test)],cwd=tmp,check=True,timeout=5)
print("PASS: 19 scenarios × 2 auto output configurations")
