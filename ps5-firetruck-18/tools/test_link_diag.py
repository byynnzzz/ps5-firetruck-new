from pathlib import Path
import tempfile,subprocess
base=Path(__file__).resolve().parent
stub=(base/'test_uart_keys.c').read_text().split('static unsigned servo_edge')[0]
test=r"""
#include <string.h>
static void check(uint16_t t,const char *expect){
    char line[18]="................#";
    link_line(line,t);
    assert(!strncmp(line,expect,16)&&line[16]=='#');
}
int main(void){
    frame(0,0,0);tick(500);check(500,"................");
    frame(F_CONNECTED,0,0);tick(499);check(999,"................");
    for(int i=0;i<12;i++)frame(0,0,1);
    tick(1);check(1000,"UART LOST ERR012");
    frame(0,0,0);check(1200,"UART LOST ERR012");
    frame(F_CONNECTED,0,0);check(1250,"LAST UART ERR012");
    check(9200,"................");
    frame(0,0,0);check(65000,"BT LOST   ERR012");
    frame(F_CONNECTED,0,0);check(15,"LAST BT   ERR012");
    check(7464,"................");
    tick(500);frame(F_CONNECTED,0,0);check(8100,"LAST UART ERR012");
    rx_bad=1000;check(8150,"LAST UART ERR+++");
    puts("PASS UART / BT / 500 ms / checksum / recovery / rollover");
}
"""
with tempfile.TemporaryDirectory() as d:
    f=Path(d)/'test.c'
    f.write_text(stub+test)
    subprocess.run(['cc','-std=c99','-Wno-unknown-pragmas','-I',str(base),'-I',str(base/'mock_pic'),str(f),'-o',d+'/test'],check=True)
    subprocess.run([d+'/test'],check=True)
