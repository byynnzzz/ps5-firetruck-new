"""在模擬 PIC 暫存器核對雙向慢衰減的腳位、時槽、轉向及保護。"""
from pathlib import Path
import subprocess
import tempfile

tools = Path(__file__).resolve().parent
# 與自動尋火測試共用同一組模擬周邊及 20 ms 的 UART 封包。
fixture = (tools / 'test_auto_search.py').read_text().split('driver = mock +')[0]
scope = {'__file__': str(tools / 'test_auto_search.py')}
exec(fixture,scope)
driver = scope['mock'] + r"""
#include <stdlib.h>
#include <string.h>
static int g,scenario,t;
static int command(int side){
    uint16_t pwm=side ? CCPR2L*4+((CCP2CON>>4)&3) : CCPR1L*4+((CCP1CON>>4)&3);
    int dir=side ? R_DIR : L_DIR;
    unsigned ccp=side?CCP2CON:CCP1CON;
    int rc=side?LATCbits.LATC1:LATCbits.LATC2;
    int reverse=side?rev_right:rev_left;
    if(reverse){
        assert(!ccp && rc && DRV_SLP);
        return -reverse;
    }
    if(!ccp){assert(!pwm && !dir && !rc);return 0;}
    assert((ccp&15)==12 && dir && pwm>0 && pwm<1023);
    return 1023-pwm;
}
static int drive(int p){return p*1023/100;}
static int simulate(int mode, int angle){

    int slow=25+5*g;
    const int caps[]={0,30,55,80};
    int forward=caps[g], rev=caps[g], turn=slow;
    int left=command(0),right=command(1);
    int x=0,y=100;
    uint8_t f=F_CONNECTED,f2=F2_UNLOCK;
    assert(!auto_state && mode==MODE_MAN);
    assert(left<=drive(caps[g]) && right<=drive(caps[g]));
    assert(left>=-caps[g] && right>=-caps[g]);
    if(t<=20 || t>=52) assert(!left && !right);
    if(t>=39 && t<=51){
        switch(scenario){
          case 0: case 10: case 16:
            assert(left==drive(forward) && right==drive(forward));
            assert(trace_move=='F' && peak_pct[0]==forward && peak_pct[1]==forward);
            break;
          case 1: case 17:
            assert(left==-rev && right==-rev && trace_move=='R');
            assert(peak_pct[0]==rev && peak_pct[1]==rev);break;
          case 14: assert(left==-(25+(rev-25)/2) && right==left);break;
          case 15: assert(left==0 && right==-turn);break;
          case 2: assert(left==drive(turn) && right==-turn && trace_move=='T');break;
          case 3: assert(left==-turn && right==drive(turn) && trace_move=='T');break;
          default: assert(!left && !right);
        }
    }
    if(t==54)return 0;
    ++t;
    PORTBbits.RB5=!(scenario==4 && t>=27 && t<=30);
    if(t>=8 && t<=10)f|=g==1?F_L1:g==3?F_R1:0;
    if(scenario==1 || scenario==8 || scenario>=11)y=-100;
    if(scenario==14)y=-50;
    if(scenario==15){x=50;y=-50;}
    if(scenario==16)y=99;
    if(scenario==17)y=-99;
    if(scenario==8)sim_cm=3;
    if(scenario==9 && t>=23)sim_adc=175;
    if(scenario==2 || scenario==3){x=scenario==2?100:-100;y=0;}
    if(scenario==10 && g==2)x=13;
    if(t<20 || t>=52)x=y=0;
    if((scenario==5 || scenario==11) && t>=27)f2=0;
    if((scenario==6 || scenario==12) && t>=27)f=0;
    if((scenario==7 || scenario==13) && t>=27){tick(510);assert(!DRV_SLP&&!command(0)&&!command(1));return 1;}
    uint8_t b[]={0xaa,x,y,0,f,f2,x^y^f^f2};
    PIR1bits.RCIF=1;
    for(int i=0;i<7;i++){RCREG=b[i];isr();}
    PIR1bits.RCIF=0;tick(20);return 1;
}
int main(int argc,char** argv){
    g=atoi(argv[1]); scenario=atoi(argv[2]);
    DRV_SLP=1;
    for(int side=0;side<2;side++) for(int v=-100;v<=100;v++){
        int pct=v?25+abs(v)*(g*5)/100:0;
        rx_watchdog_ms=500;
        motor_set(side,v,25+5*g);
        assert(command(side)==(v>0?drive(pct):-pct));
        assert(cmd_pct[side]==pct);
        if(v<0){
            int active=0;
            for(int j=0;j<100;j++){
                if(j%2==0)motor_set(side,v,25+5*g);
                tick(1);
                assert((side?LATCbits.LATC1:LATCbits.LATC2)==1);
                assert(!(side?CCP2CON:CCP1CON));
                active+=!(side?R_DIR:L_DIR);
            }
            assert(active==pct);
        }
        motor_set(side,0,35);assert(!command(side));tick(4);assert(!command(side));
    }
    for(int cap=30;cap<=80;cap+=25){
        for(int v=1;v<=100;v++){
            rx_watchdog_ms=500;DRV_SLP=1;
            int pct=25+v*(cap-25)/100;
            motor_set(0,-v,cap);motor_set(1,-v,cap);
            int la=0,ra=0;
            for(int i=0;i<100;i++){tick(1);la+=!L_DIR;ra+=!R_DIR;}
            assert(la==pct && ra==pct);
            motor_set(0,0,cap);motor_set(1,0,cap);
            motor_set(0,v,cap);motor_set(1,v,cap);
            assert(command(0)==drive(pct)&&command(1)==drive(pct));
            motor_set(0,0,cap);motor_set(1,0,cap);
        }
    }
    char lcd[18]="                #";
    trace_move='R';trace_bz='0';trace_ir=0;peak_pct[0]=peak_pct[1]=80;
    trace_line(lcd); assert(!strcmp(lcd,"R 80/ 80 B0 IR:0#"));
    peak_pct[1]=55;trace_ir=1;
    trace_line(lcd); assert(!strcmp(lcd,"R 80/ 55 B0 IR:1#"));
    trace_move=trace_ir=0;
    rx_watchdog_ms=500;DRV_SLP=1;
    motor_set(0,-100,30);motor_set(1,-100,40);
    int a=0,b=0;
    for(int i=0;i<100;i++){
        tick(1);a+=!L_DIR;b+=!R_DIR;
        assert(LATCbits.LATC1 && LATCbits.LATC2);
    }
    assert(a==30 && b==40);
    pulse_left=1;tick(1);assert(!DRV_SLP && !command(0) && !command(1));
    tick(30);assert(!command(0) && !command(1));pulse_done=0;
    rx_watchdog_ms=0;DRV_SLP=1;
    motor_set(0,80,30);motor_set(1,-80,40);
    assert(!command(0)&&!command(1));
    DRV_SLP=0;ms_ticks=0;
    pic_main();return 0;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    d=Path(tmp)
    (d/'main.c').write_text(scope['code'])
    (d/'sim.c').write_text(driver)
    subprocess.run(['cc','-std=c99','-Wno-unknown-pragmas','-I',str(tools/'mock_pic'),'sim.c','-o','sim'],cwd=tmp,check=True)
    for gear in [1,2,3]:
        for test in range(18):
            subprocess.run(['./sim',str(gear),str(test)],cwd=tmp,check=True,timeout=5)
print('PASS 雙側 × 三檔 × 201 指令與 倒車時槽、雙側獨立、54 組行駛及保護情境')
